# This file explores direct and relay energy costs on a small symmetric graph.
from __future__ import annotations

from itertools import combinations, product
from typing import Dict, Iterable, List, Tuple

NodeType = str
Edge = Tuple[str, str]
RelayEntry = Tuple[str, float]

NODES = ("O", "A", "B", "C", "D", "E", "F")
STATE_PAIRS = tuple(product(("non", "chg"), repeat=2))
RELAY_TYPES = ("non", "chg")

DISTANCES: Dict[Edge, int] = {
    ("O", "A"): 1300,
    ("O", "B"): 800,
    ("O", "C"): 1200,
    ("O", "D"): 1000,
    ("O", "E"): 1800,
    ("O", "F"): 1600,
    ("A", "B"): 600,
    ("A", "C"): 600,
    ("A", "D"): 1000,
    ("A", "E"): 1100,
    ("A", "F"): 1300,
    ("B", "C"): 500,
    ("B", "D"): 600,
    ("B", "E"): 1100,
    ("B", "F"): 1000,
    ("C", "D"): 600,
    ("C", "E"): 700,
    ("C", "F"): 700,
    ("D", "E"): 1100,
    ("D", "F"): 700,
    ("E", "F"): 600,
}

SLOPE = 9.56
OFFSETS = {
    ("non", "non"): 328,
    ("non", "chg"): 3735,
    ("chg", "non"): 6278,
    ("chg", "chg"): 9685,
}


#==========================================================================================
# Look up the symmetric edge distance between two nodes.

def edge_distance(a: str, b: str) -> int:
    return DISTANCES.get((a, b), DISTANCES[(b, a)])


#==========================================================================================
# Compute edge energy from distance and endpoint node states.

def energy(distance: int, start_type: NodeType, end_type: NodeType) -> float:
    return SLOPE * distance + OFFSETS[(start_type, end_type)]


#==========================================================================================
# Build the direct-energy lookup table for every unordered node pair.

def direct_energy_table() -> Dict[Edge, Dict[Tuple[NodeType, NodeType], float]]:
    return {
        (a, b): {
            pair: energy(edge_distance(a, b), pair[0], pair[1])
            for pair in STATE_PAIRS
        }
        for a, b in combinations(NODES, 2)
    }


#==========================================================================================
# Find feasible relay nodes for each start-end node-state combination on one edge.

def relay_points(a: str, b: str) -> Dict[Tuple[NodeType, NodeType], Dict[str, List[RelayEntry]]]:
    distance_ab = edge_distance(a, b)
    relays: Dict[Tuple[NodeType, NodeType], Dict[str, List[RelayEntry]]] = {}
    for start_type, end_type in STATE_PAIRS:
        direct_half = energy(distance_ab, start_type, end_type) / 2.0
        relay_map = {"relay_non": [], "relay_chg": []}
        for relay_type in RELAY_TYPES:
            relay_key = f"relay_{relay_type}"
            for relay in NODES:
                if relay in (a, b):
                    continue
                total = (
                    energy(edge_distance(a, relay), start_type, relay_type)
                    + energy(edge_distance(b, relay), end_type, relay_type)
                )
                if direct_half > total / 3.0:
                    relay_map[relay_key].append((relay, total))
        relays[(start_type, end_type)] = relay_map
    return relays


#==========================================================================================
# Format relay candidates and record their ranking metadata.

def _format_relay_entries(
    entries: Iterable[RelayEntry],
    direct: float,
    relay_rankings: List[Dict[str, object]],
    a: str,
    b: str,
    start_type: str,
    relay_type: str,
    end_type: str,
) -> str:
    ranked = sorted(entries, key=lambda item: item[1] / direct)
    if not ranked:
        return "-"
    parts = []
    for relay, total in ranked:
        ratio = total / direct
        parts.append(f"{relay} {total:,.0f} ({ratio:.2f}x, more{total - direct})")
        relay_rankings.append(
            {
                "path": f"{a}{relay}{b}",
                "start_type": start_type[:1],
                "relay_type": relay_type[:1],
                "end_type": end_type[:1],
                "total": total,
                "ratio": ratio,
            }
        )
    return "; ".join(parts)


#==========================================================================================
# Print the direct-energy table, relay candidates, and ranked relay summary.

def main() -> None:
    direct_energy = direct_energy_table()
    relay_rankings: List[Dict[str, object]] = []
    header = "edge  distance  non->non    non->chg    chg->non    chg->chg"
    print(header)
    print("-" * len(header))

    for (a, b), values in direct_energy.items():
        print(
            f"{a}{b:<4} "
            f"{edge_distance(a, b):8d} "
            f"{values[('non', 'non')]:10.2f} "
            f"{values[('non', 'chg')]:10.2f} "
            f"{values[('chg', 'non')]:10.2f} "
            f"{values[('chg', 'chg')]:10.2f}"
        )

    print("\nRelay points (format: start->end: relay_non | relay_chg)")
    print("-" * 60)
    for a, b in combinations(NODES, 2):
        print(f"{a}{b}:")
        relays = relay_points(a, b)
        for start_type, end_type in STATE_PAIRS:
            direct = direct_energy[(a, b)][(start_type, end_type)]
            relay_non = _format_relay_entries(
                relays[(start_type, end_type)]["relay_non"],
                direct,
                relay_rankings,
                a,
                b,
                start_type,
                "non",
                end_type,
            )
            relay_chg = _format_relay_entries(
                relays[(start_type, end_type)]["relay_chg"],
                direct,
                relay_rankings,
                a,
                b,
                start_type,
                "chg",
                end_type,
            )
            print(f"  {start_type[:1]}->{end_type[:1]}: {relay_non:<60s} | {relay_chg}")
        print()

    if relay_rankings:
        print("Ranked relay paths (ascending energy ratio)")
        print("-" * 60)
        for idx, entry in enumerate(sorted(relay_rankings, key=lambda item: item["ratio"]), start=1):
            states = f"{entry['start_type']}->{entry['relay_type']}->{entry['end_type']}"
            print(f"{idx:2d}. {entry['path']}({states}) {entry['total']:>12,.0f} energy  {entry['ratio']:.2f}x")


if __name__ == "__main__":
    main()
