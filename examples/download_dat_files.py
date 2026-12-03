"""Check that every airfoil with both coordinates and polars in the package parses."""
from acdesign.airfoils.airfoil import Airfoil
from acdesign.airfoils.polar import available_sections

for section in sorted(available_sections()):
    try:
        Airfoil.local(section)
    except Exception as e:
        print(f"could not parse {section}: {e}")
