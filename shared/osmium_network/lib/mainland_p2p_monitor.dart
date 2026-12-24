import 'dart:async';
import 'dart:ffi';

enum P2pFailure {
  delayedAndLossy,
  repeatedLoss,
  highLatency,
  noPong,
  noVideo,
}

class MainlandP2pMonitor {
  static const unclassified = 32;

  static int? hintFromBridge(Map<dynamic, dynamic> message) {
    if (!message.containsKey('mainlandP2p')) return unclassified;
    if (message['mainlandP2p'] != true) return null;
    final hint = message['mainlandHint'];
    return hint is int && hint >= 0 && hint < unclassified ? hint : 0;
  }

  MainlandP2pMonitor._(DynamicLibrary lib)
    : configure = lib.lookupFunction<
        Void Function(Pointer<Void>, Int32),
        void Function(Pointer<Void>, int)
      >(
        'OsmiumMobile_ConfigureMainlandP2p',
      ),
      _failure = lib.lookupFunction<Int32 Function(Pointer<Void>), int Function(Pointer<Void>)>(
        'OsmiumMobile_GetMainlandP2pFailure',
      );

  static MainlandP2pMonitor? tryLoad(DynamicLibrary lib) =>
      lib.providesSymbol('OsmiumMobile_ConfigureMainlandP2p') &&
          lib.providesSymbol('OsmiumMobile_GetMainlandP2pFailure')
      ? MainlandP2pMonitor._(lib)
      : null;

  final void Function(Pointer<Void>, int) configure;
  final int Function(Pointer<Void>) _failure;

  Timer watch(
    Pointer<Void> transport, {
    required bool Function() active,
    required Future<void> Function(P2pFailure reason, bool Function() stillNeeded) recover,
  }) {
    final clock = Stopwatch()..start();
    var retryAt = 0;
    var pending = false;
    return Timer.periodic(const Duration(milliseconds: 100), (timer) {
      if (pending || clock.elapsedMilliseconds < retryAt || !active()) return;
      final code = _failure(transport);
      if (code <= 0 || code > P2pFailure.values.length) return;
      pending = true;
      bool stillNeeded() => timer.isActive && active() && _failure(transport) == code;
      unawaited(
        recover(P2pFailure.values[code - 1], stillNeeded).whenComplete(() {
          pending = false;
          retryAt = stillNeeded() ? clock.elapsedMilliseconds + 4000 : 0;
        }),
      );
    });
  }
}
