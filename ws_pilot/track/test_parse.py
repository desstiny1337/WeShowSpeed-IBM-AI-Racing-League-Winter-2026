"""Synthetic tests for the track parser (no TORCS needed)."""
import math

from ws_pilot.track import parse

R = 100.0
# four 90-degree left segments of radius R -> a closed circle
CIRCLE = """<?xml version="1.0"?>
<!DOCTYPE params SYSTEM "x.dtd" [
<!ENTITY default-surfaces SYSTEM "s.xml">
]>
<params name="c" type="trackdef"><section name="Surfaces">&default-surfaces;</section>
<section name="Main Track"><attnum name="width" unit="m" val="10"/>
<attnum name="profil steps length" unit="m" val="5"/>
<section name="Left Side"><attnum name="width" unit="m" val="4"/><attstr name="surface" val="grass"/></section>
<section name="Track Segments">%s</section></section></params>"""
SEG = ('<section name="s%d"><attstr name="type" val="lft"/>'
       '<attnum name="arc" unit="deg" val="90"/><attnum name="radius" unit="m" val="100"/></section>')


def _circle():
    return parse.parse_xml_text(CIRCLE % "".join(SEG % i for i in range(1, 5)), "c", 1.0)


def test_circle_curvature_and_closure():
    tr = _circle()
    assert abs(tr["length"] - 2 * math.pi * R) < 1e-6
    assert all(abs(k - 1.0 / R) < 1e-9 for k in tr["curvature"])
    assert tr["closure"]["dist"] < 1e-6
    assert abs(tr["closure"]["dheading_deg"]) < 1e-6
    assert tr["width"][0] == 10.0 and tr["side_l"][0] == 4.0 and tr["kind_l"][0] == parse.K_GRASS


def test_right_turn_negative():
    xml = CIRCLE % (SEG.replace('"lft"', '"rgt"') % 1)
    tr = parse.parse_xml_text(xml, "r", 1.0)
    assert all(k < 0 for k in tr["curvature"])
