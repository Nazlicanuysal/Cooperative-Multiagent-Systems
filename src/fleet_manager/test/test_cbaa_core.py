"""cbaa_core birim testleri: rapordaki denklemlere birebir uyum."""

import math

from fleet_manager.cbaa_core import CbaaState, consensus, local_bid, outbids, path_length
import pytest

W1, W2, ALPHA = 0.7, 0.3, 0.2


# --------------------------------------------------------------- yerel teklif
@pytest.mark.parametrize('d,b', [(0.0, 1.0), (3.0, 0.9), (3.6, 0.6), (10.0, 0.15)])
def test_local_bid_matches_formula(d, b):
    expected = W1 * math.exp(-ALPHA * d) + W2 * b
    assert local_bid(d, b, W1, W2, ALPHA) == pytest.approx(expected, abs=1e-12)


def test_local_bid_known_value():
    # d = 3 m, B = 0.9 -> 0.7 * e^-0.6 + 0.27 = 0.7 * 0.548812 + 0.27
    assert local_bid(3.0, 0.9, W1, W2, ALPHA) == pytest.approx(0.654168, abs=1e-6)


@pytest.mark.parametrize('d', [-1.0, -0.001, float('nan'), float('inf'), None])
def test_unreachable_task_bids_zero(d):
    assert local_bid(d, 1.0, W1, W2, ALPHA) == 0.0


def test_battery_is_clipped_to_unit_interval():
    assert local_bid(2.0, 1.7, W1, W2, ALPHA) == local_bid(2.0, 1.0, W1, W2, ALPHA)
    assert local_bid(2.0, -0.3, W1, W2, ALPHA) == local_bid(2.0, 0.0, W1, W2, ALPHA)


def test_bid_decreases_with_distance_and_increases_with_battery():
    assert local_bid(1.0, 0.5, W1, W2, ALPHA) > local_bid(2.0, 0.5, W1, W2, ALPHA)
    assert local_bid(2.0, 0.8, W1, W2, ALPHA) > local_bid(2.0, 0.5, W1, W2, ALPHA)


def test_path_length():
    assert path_length([(0, 0), (3, 0), (3, 4)]) == pytest.approx(7.0)
    assert path_length([(1, 1)]) == 0.0
    assert path_length([]) == 0.0


# ------------------------------------------------------------------- uzlaşma
def test_outbids_tie_break_prefers_smaller_agent_id():
    assert outbids(0.5, 'amr_1', 0.5, 'amr_2')
    assert not outbids(0.5, 'amr_2', 0.5, 'amr_1')
    assert outbids(0.6, 'amr_2', 0.5, 'amr_1')
    assert not outbids(0.0, 'amr_1', 0.0, '')


def test_consensus_is_max_over_neighbors_and_self():
    own = ({'t1': 0.4, 't2': 0.0}, {'t1': 'amr_1', 't2': ''})
    nb2 = ({'t1': 0.6, 't2': 0.3}, {'t1': 'amr_2', 't2': 'amr_2'})
    nb3 = ({'t1': 0.5, 't2': 0.7}, {'t1': 'amr_3', 't2': 'amr_3'})
    y, z = consensus(['t1', 't2'], [own, nb2, nb3])
    assert y == {'t1': 0.6, 't2': 0.7}
    assert z == {'t1': 'amr_2', 't2': 'amr_3'}


def test_consensus_drops_ineligible_winners():
    own = ({'t1': 0.0}, {'t1': ''})
    stale = ({'t1': 0.9}, {'t1': 'amr_2'})
    y, z = consensus(['t1'], [own, stale], eligible={'amr_1'})
    assert (y['t1'], z['t1']) == (0.0, '')


# ---------------------------------------------------------- açık artırma fazı
def _state(agent, bids):
    s = CbaaState(agent)
    for j, (d, b) in bids.items():
        s.add_task(j)
        s.set_bid(j, d, b, W1, W2, ALPHA)
    return s


def test_auction_selects_highest_local_bid():
    s = _state('amr_1', {'t1': (5.0, 0.5), 't2': (1.0, 0.5)})
    assert s.auction(can_bid=True) == 't2'
    assert s.z['t2'] == 'amr_1' and s.y['t2'] == s.c['t2']


def test_auction_skips_unreachable_and_respects_can_bid():
    s = _state('amr_1', {'t1': (-1.0, 0.9)})
    assert s.auction(can_bid=True) is None
    s2 = _state('amr_1', {'t1': (1.0, 0.9)})
    assert s2.auction(can_bid=False) is None
    assert s2.z['t1'] == ''


def test_outbid_agent_releases_assignment():
    s = _state('amr_2', {'t1': (1.0, 0.2)})
    s.auction(True)
    s.update([({'t1': 0.95}, {'t1': 'amr_1'})])
    assert s.assigned is None
    assert s.winner_of('t1') == 'amr_1'


def test_release_own_after_becoming_unable_to_bid():
    s = _state('amr_1', {'t1': (1.0, 0.9)})
    s.auction(True)
    s.auction(False)
    assert s.assigned is None and s.z['t1'] == ''


def _run_rounds(agents, rounds, eligible=None):
    """Senkron CBAA turları: her turda auction + y(t) = max_k y_k(t-1)."""
    for _ in range(rounds):
        for a in agents:
            a.auction(True)
        snapshot = {a.agent_id: (dict(a.y), dict(a.z)) for a in agents}
        for a in agents:
            nbs = [v for k, v in snapshot.items() if k != a.agent_id]
            a.update(nbs, eligible)


def test_two_agents_two_tasks_converge_to_conflict_free_assignment():
    # Simülasyondaki senaryo: amr_1 (B=0.9) ve amr_2 (B=0.6)
    a1 = _state('amr_1', {'t1': (3.0, 0.9), 't2': (3.6, 0.9)})
    a2 = _state('amr_2', {'t1': (3.6, 0.6), 't2': (3.0, 0.6)})
    _run_rounds([a1, a2], rounds=4)
    assert a1.assigned == 't1' and a2.assigned == 't2'
    assert a1.z == a2.z == {'t1': 'amr_1', 't2': 'amr_2'}
    assert a1.y == a2.y


def test_two_agents_one_task_battery_decides():
    # amr_2 daha yakın (3.0 m) ama bataryası düşük; amr_1 (3.6 m, B=0.9) kazanır
    a1 = _state('amr_1', {'t1': (3.6, 0.9)})
    a2 = _state('amr_2', {'t1': (3.0, 0.6)})
    _run_rounds([a1, a2], rounds=3)
    assert a1.assigned == 't1' and a2.assigned is None
    assert a1.z['t1'] == a2.z['t1'] == 'amr_1'


def test_outbid_agent_moves_to_next_best_task():
    # Her ikisi de önce t1'i ister; kaybeden t2'ye geçmeli
    a1 = _state('amr_1', {'t1': (1.0, 0.9), 't2': (4.0, 0.9)})
    a2 = _state('amr_2', {'t1': (1.0, 0.5), 't2': (4.0, 0.5)})
    _run_rounds([a1, a2], rounds=4)
    assert a1.assigned == 't1' and a2.assigned == 't2'


def test_three_agents_more_agents_than_tasks():
    a1 = _state('amr_1', {'t1': (2.0, 0.5)})
    a2 = _state('amr_2', {'t1': (1.0, 0.5)})
    a3 = _state('amr_3', {'t1': (3.0, 0.5)})
    _run_rounds([a1, a2, a3], rounds=3)
    winners = [a.agent_id for a in (a1, a2, a3) if a.assigned == 't1']
    assert winners == ['amr_2']


def test_remove_task_clears_assignment():
    s = _state('amr_1', {'t1': (1.0, 0.9)})
    s.auction(True)
    s.remove_task('t1')
    assert s.assigned is None and 't1' not in s.y and s.tasks == []
