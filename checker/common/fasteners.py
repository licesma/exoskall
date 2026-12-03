"""The bought fasteners a plan's holes are measured for: heat-set inserts and the screws in them.

A robot's tool interface is reproduced on a printed face as heat-set insert bores (the tool's
bolts screw into brass inserts pressed into the print), and a printed part bolted to another
(generator v5's cup, EXO-916) is held by screws into inserts in the part under it. Rule 2c sizes
each threaded hole of the robot's interface as its thread's insert bore; rule 5 judges each
insert bore's depth and wall, and how far a screw reaches into its insert.

INSERTS, by thread: the bore (hole diameter D3), the insert's length L and its least wall W of
the CNC Kitchen standard heat-set inserts ("CNC Kitchen Threaded Inserts Set - Standard",
3djake.com/cnc-kitchen/threaded-inserts-set-standard, its dimension table, read 2026-12-02:
M2 L 3.0 D3 3.2 W 1.3; M3 L 5.7 D3 4.0 W 1.6; M4 L 8.1 D3 5.6 W 2.1; M5 L 9.5 D3 6.4 W 2.6;
M6 L 12.7 D3 8.0 W 3.3; mm). M6's bore is the owner's 8.1 (EXO-962, the generators' bore, the
same maker's XL set; provisional until a printed test piece), within INSERT_BORE_TOL_MM of the
table's 8.0. M2.5 is left out: its bore is M3's, so a bore could not tell the two apart.

NUT_HEIGHT_MM: the height m (max) of the ISO 4032 regular hexagon nut of each thread (ISO
4032:2012, Table 1): a screw that engages its insert at least this far holds as a standard nut
does.

CLEARANCE_D_MM: the fine series clearance hole of each thread (ISO 273:1979, Table 1), the
least a screw passes through; HEAD_D_MM: the head diameter dk (max) of the ISO 4762 socket head
cap screw (ISO 4762:2004, Table 1), the least a counterbore holds (EXO-1001: a cup screw drawn
through a 0.02 mm hole passed).
"""
import collections

Insert = collections.namedtuple('Insert', 'bore_mm length_mm wall_mm')

INSERTS = {'M2': Insert(3.2, 3.0, 1.3),
           'M3': Insert(4.0, 5.7, 1.6),
           'M4': Insert(5.6, 8.1, 2.1),
           'M5': Insert(6.4, 9.5, 2.6),
           'M6': Insert(8.1, 12.7, 3.3)}
INSERT_BORE_TOL_MM = 0.2      # a bore within this of its thread's insert bore takes the insert,
                              # either side (provisional, as the bore: EXO-962)
NUT_HEIGHT_MM = {'M2': 1.6, 'M3': 2.4, 'M4': 3.2, 'M5': 4.7, 'M6': 5.2}
CLEARANCE_D_MM = {'M2': 2.2, 'M3': 3.2, 'M4': 4.3, 'M5': 5.3, 'M6': 6.4}
HEAD_D_MM = {'M2': 3.8, 'M3': 5.5, 'M4': 7.0, 'M5': 8.5, 'M6': 10.0}


def insert_of(thread):
    """The Insert of a thread ('M6'), or None for a thread the table does not hold."""
    return INSERTS.get(thread) if isinstance(thread, str) else None


def thread_of_bore(d_mm):
    """The thread whose insert bore a drilled bore of diameter d_mm is (within
    INSERT_BORE_TOL_MM), or None: a bore is read as an insert bore by its size, never by its
    label."""
    for thread, ins in sorted(INSERTS.items()):
        if abs(d_mm - ins.bore_mm) <= INSERT_BORE_TOL_MM:
            return thread
    return None
