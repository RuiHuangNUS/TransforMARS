from typing import Dict, Set, Tuple

Coord = Tuple[int, int]

SCENARIOS: Dict[str, Dict[str, object]] = {
    # Case 1：heart shape 2 faults
    "heart": {
        "INIT": {
            1:(-1,1), 2:(1,1),
            3:(-2,0), 4:(-1,0), 5:(0,0), 6:(1,0), 7:(2,0),
            8:(-1,-1), 9:(0,-1), 10:(1,-1),
            11:(0,-2),
        },
        "FAULTY": {3, 11},
        "TARGET_GEOMETRY": {
            (-1,1), (1,1),
            (-2,0), (-1,0), (0,0), (1,0), (2,0),
            (-1,-1), (0,-1), (1,-1),
            (0,-2),
        },
        "TARGET_FAULT_CENTERS": {3:(0,0), 11:(0,-1)},
    },

    # Case 2：3x3 2 faults
    "3x3_2f": {
        "INIT": {
            1: (-1, 1), 2: (0, 1), 3: (1, 1),
            4: (-1, 0), 5: (0, 0), 6: (1, 0),
            7: (-1, -1), 8: (0, -1), 9: (1, -1),
        },
        "FAULTY": {1, 7},
        "TARGET_GEOMETRY": {
            (-1, 1), (0, 1), (1, 1),
            (-1, 0), (0, 0), (1, 0),
            (-1, -1), (0, -1), (1, -1),
        },
        "TARGET_FAULT_CENTERS": {1: (0, 1), 7: (0, 0)},
    },

    # Case 3：3x2 2 faults
    "3x2_2f": {
        "INIT": {
            1: (-1, 1), 2: (0, 1), 3: (1, 1),
            4: (-1, 0), 5: (0, 0), 6: (1, 0),
        },
        "FAULTY": {2, 6},
        "TARGET_GEOMETRY": {
            (-1, 1), (0, 1), (1, 1),
            (-1, 0), (0, 0), (1, 0),
        },
        "TARGET_FAULT_CENTERS": {2: (0, 1), 6: (0, 0)},
    },

    # Case 4：3x3 hollow 2 faults
    "3x3_hollow_2f": {
        "INIT": {
            1: (-1, 1), 2: (0, 1), 3: (1, 1),
            4: (-1, 0), 5: (1, 0),
            6: (-1, -1), 7: (0, -1), 8: (1, -1),
        },
        "FAULTY": {1, 8},
        "TARGET_GEOMETRY": {
            (-1, 1), (0, 1), (1, 1),
            (-1, 0), (1, 0),
            (-1, -1), (0, -1), (1, -1),
        },
        "TARGET_FAULT_CENTERS": {1: (0, 1), 8: (0, -1)},
    },

    }

# Pre-declaration (placeholder default values)
INIT: Dict[int, Coord] = {}
FAULTY: Set[int] = set()
TARGET_GEOMETRY: Set[Coord] = set()
TARGET_FAULT_CENTERS: Dict[int, Coord] = {}