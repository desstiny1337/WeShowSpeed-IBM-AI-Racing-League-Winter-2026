"""Генерирует race xml из runs/env/race_corkscrew.xml: трасса, круги (+1 как в evaluate.py), idx драйвера (-> порт 3001+idx).
python3 make_race_xml.py --template T --track aalborg --laps 3 --idx 2 --display "results only" --out X
Только stdlib, Python 3.9."""
import argparse
import re


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--template", required=True)
    ap.add_argument("--track", default="corkscrew")
    ap.add_argument("--category", default="road")
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--idx", type=int, default=0)
    ap.add_argument("--display", default="results only")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    txt = open(a.template, encoding="utf-8").read()
    txt = re.sub(r'(<attstr name="name" val=")corkscrew(")', r"\g<1>%s\2" % a.track, txt, count=1)
    txt = re.sub(r'(<attstr name="category" val=")[^"]*(")', r"\g<1>%s\2" % a.category, txt, count=1)
    txt = re.sub(r'(<attnum name="laps" val=")[^"]*(")', r"\g<1>%d\2" % (a.laps + 1), txt, count=1)
    txt = re.sub(r'(<attstr name="display mode" val=")[^"]*(")', r"\g<1>%s\2" % a.display, txt, count=1)
    # оба вхождения idx (Drivers и Drivers Start List); "focused idx" не затрагивается
    txt, n = re.subn(r'(<attnum name="idx" val=")\d+(")', r"\g<1>%d\2" % a.idx, txt)
    assert n == 2, "ожидалось 2 вхождения idx, найдено %d" % n
    with open(a.out, "w", encoding="utf-8") as f:
        f.write(txt)


if __name__ == "__main__":
    main()
