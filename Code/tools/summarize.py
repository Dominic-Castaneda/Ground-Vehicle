#!/usr/bin/env python3
"""python summarize.py RUN_JSON... > Results.md"""
import json, sys
NAME = dict(clear="Clear route", offset_left="Put down 9 cm and 8 degrees off", offset_right="Put down 10 cm and 9 degrees off the other way",
    box="Box on the route in the lab", tote_storeroom="Tote on the route in the storeroom", two_boxes="A box in each room", person="Person walks across",
    person_and_box="Person walks across, then a box", sudden_box="Box put down right in front of it", door_shut="Doorway shut for 15 s, then opened",
    door_stays_shut="Doorway stays shut", box_by_robot="Box on the route, just before the destination", box_by_shelves="Box on the route in the storeroom")
R = [json.load(open(f)) for f in sys.argv[1:]]
print("| Run | Reached the destination | Off the destination | Off the route, mean / most | Nearest it came to the new thing | Touches | Time |\n|---|---|---|---|---|---|---|")
for r in R:
    n, p = r["gap_to_new_cm"], r["gap_to_person_cm"]
    near = ", ".join(([f"{n:.0f} cm"] if n == n else []) + ([f"person {p:.0f} cm"] if p is not None else [])) or "nothing there"
    o = r["route_off_cm"]
    print(f"| {NAME[r['scenario']]} | {'yes' if r['arrived'] else 'no, stopped and waited'} | " + (f"{r['goal_off_cm']} cm, {abs(r['goal_turn_deg'])} deg" if r['arrived'] else "-") +
          f" | {o['mean']} / {o['max']} cm | {near} | {r['touches']} | {r['seconds']:.0f} s |")
