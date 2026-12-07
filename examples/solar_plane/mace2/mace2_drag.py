"""The drag items shared by the MACE2 options, sized from each option's geometry."""

from acdesign.aircraft.wing import Wing
from acdesign.airfoils import Airfoil
from acdesign.performance.drag import DragItem
from acdesign.solar_wing import SolarWing


def mace2_drag_items(
    main_wing: SolarWing,
    hstab: SolarWing,
    fin: Wing,
    wing_airfoil: Airfoil,
    tail_airfoil: Airfoil,
    pod: tuple[float, float] = (1.1, 0.16),
    boom: tuple[float, float] = (1.9, 0.1),
) -> list[DragItem]:
    """pod and boom are (length, diameter) in m."""
    wing_t = wing_airfoil.thickness * main_wing.wing.C(0)  # section thickness at the root, m
    tail_t = tail_airfoil.thickness * hstab.wing.C(0)
    # flaps and ailerons span the whole main wing (flap_w, aileron_w), the
    # elevator the whole hstab, the rudders both fins
    control_area = main_wing.wing.S + hstab.wing.S + 2 * fin.S
    return [
        DragItem.body("pod", *pod),
        DragItem.body("booms", *boom, n=2),
        DragItem.junctions("wing junctions", wing_t, wing_airfoil.thickness, n=6),  # pod 2, booms 2 x 2
        # each fin meets the hstab tip and its boom, 2 corners each
        DragItem.junctions("tail junctions", tail_t, tail_airfoil.thickness, n=8),
        DragItem.control_gaps("control-surface gaps", control_area),
        DragItem(
            "sensors",
            0.1 * 0.05,
            low=0.5,
            high=1.5,
            source="Earlier MACE2 value: 100 mm x 50 mm frontal area at CD 1.0. Low 0.5x: faired "
            "into the pod. High 1.5x: brackets and cables. Sensor layout not fixed yet.",
        ),
        DragItem.cylinder("antennas", 0.006, 0.06, n=2),
        DragItem(
            "control horns etc",
            0.002 * 0.0005,
            low=0.5,
            high=30,
            source="Earlier MACE2 value, 0.002 x 0.0005 m^2. High 30x: one 2 mm x 15 mm horn at "
            "CD 1 is 3e-5 m^2.",
        ),
    ]
