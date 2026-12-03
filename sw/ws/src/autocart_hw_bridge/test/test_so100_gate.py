"""Elec rev C8: the bridge's SO-100 seated interlock (replaces the SO100_STOWED lever switch)."""
import json

from autocart_hw_bridge import protocol as P
from autocart_hw_bridge.so100_gate import So100Gate

DE = P.FLAG_DRIVE_ENABLE


def test_seated_sets_tcp_clear_and_passes_wheels():
    g = So100Gate()
    g.on_status(json.dumps({'stowed': True, 'seated': True}), 10.0)
    wl, wr, f, blocked = g.apply(10.1, 3.0, 3.0, DE)
    assert (wl, wr) == (3.0, 3.0) and f & P.FLAG_TCP_CLEAR and f & DE and not blocked


def test_not_seated_holds_wheels_and_clears_tcp_clear():
    g = So100Gate()
    g.on_status(json.dumps({'seated': False}), 10.0)
    wl, wr, f, blocked = g.apply(10.1, 3.0, -1.0, DE | P.FLAG_TCP_CLEAR)
    assert (wl, wr) == (0.0, 0.0) and not f & P.FLAG_TCP_CLEAR and blocked
    # a zero command is not a "block"
    assert g.apply(10.1, 0.0, 0.0, DE)[3] is False


def test_stale_or_missing_status_is_not_seated():
    g = So100Gate(stale_s=0.5)
    assert g.apply(0.0, 1.0, 1.0, DE)[:2] == (0.0, 0.0)          # never heard from the driver
    g.on_status('{"stowed": true}', 1.0)
    assert g.apply(1.4, 1.0, 1.0, DE)[:2] == (1.0, 1.0)
    assert g.apply(1.6, 1.0, 1.0, DE)[:2] == (0.0, 0.0)          # driver silent > 0.5 s
    g.on_status('not json', 1.7)                                  # garbage is ignored (stays stale)
    assert g.apply(1.7, 1.0, 1.0, DE)[:2] == (0.0, 0.0)


def test_disabled_gate_is_transparent():
    g = So100Gate(enabled=False)                                  # bench / SIL without an so100 driver: assume seated
    assert g.apply(0.0, 2.0, 2.0, DE) == (2.0, 2.0, DE | P.FLAG_TCP_CLEAR, False)
