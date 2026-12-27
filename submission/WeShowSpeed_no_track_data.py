#!/usr/bin/python
# snakeoil.py
# Chris X Edwards <snakeoil@xed.ch>
# Snake Oil is a Python library for interfacing with a TORCS
# race car simulator which has been patched with the server
# extentions used in the Simulated Car Racing competitions.
# http://scr.geccocompetitions.com/
#
# To use it, you must import it and create a "drive()" function.
# This will take care of option handling and server connecting, etc.
# To see how to write your own client do something like this which is
# a complete working client:
# /-----------------------------------------------\
# |#!/usr/bin/python                              |
# |import snakeoil                                |
# |if __name__ == "__main__":                     |
# |    C= snakeoil.Client()                       |
# |    for step in xrange(C.maxSteps,0,-1):       |
# |        C.get_servers_input()                  |
# |        snakeoil.drive_example(C)              |
# |        C.respond_to_server()                  |
# |    C.shutdown()                               |
# \-----------------------------------------------/
# This should then be a full featured client. The next step is to
# replace 'snakeoil.drive_example()' with your own. There is a
# dictionary which holds various option values (see `default_options`
# variable for all the details) but you probably only need a few
# things from it. Mainly the `trackname` and `stage` are important
# when developing a strategic bot.
#
# This dictionary also contains a ServerState object
# (key=S) and a DriverAction object (key=R for response). This allows
# you to get at all the information sent by the server and to easily
# formulate your reply. These objects contain a member dictionary "d"
# (for data dictionary) which contain key value pairs based on the
# server's syntax. Therefore, you can read the following:
#    angle, curLapTime, damage, distFromStart, distRaced, focus,
#    fuel, gear, lastLapTime, opponents, racePos, rpm,
#    speedX, speedY, speedZ, track, trackPos, wheelSpinVel, z
# The syntax specifically would be something like:
#    X= o[S.d['tracPos']]
# And you can set the following:
#    accel, brake, clutch, gear, steer, focus, meta
# The syntax is:
#     o[R.d['steer']]= X
# Note that it is 'steer' and not 'steering' as described in the manual!
# All values should be sensible for their type, including lists being lists.
# See the SCR manual or http://xed.ch/help/torcs.html for details.
#
# If you just run the snakeoil.py base library itself it will implement a
# serviceable client with a demonstration drive function that is
# sufficient for getting around most tracks.
# Try `snakeoil.py --help` to get started.

# for Python3-based torcs python robot client
import socket
import sys
import getopt
import os
import time
import csv
import json
import math
import bisect
import random
import select
PI= 3.14159265359

data_size = 2**17

# == Telemetry logger settings (used only with --log) ==
LOG_FLUSH_EVERY= 50       # Flush CSV to disk every N rows (50 rows ~ 1 s of driving).
OFFTRACK_TRACKPOS= 1.0    # |trackPos| above this counts as off track.
LOG_TRACK_AHEAD_IDX= 9    # Index of the straight-ahead range finder in 'track' (0 deg).

# == Gearbox without wheelspin hunting (spec 0017) ==
# With rear wheelspin in 1st gear the raw rpm hits gear_up_rpm while the car is slow;
# after the upshift rpm is below gear_down_rpm and the box jumps 1<->2 forever.
# So the driver learns each gear's ratio rpm / rear-wheel speed (rad/s) while driving
# and computes the no-slip rpm = car speed / rear radius * ratio. Shifts still use the
# real rpm (as in spec 0008); the no-slip rpm only vetoes a shift that would be undone
# at once: no upshift if the next gear would be below gear_down_rpm, no downshift if
# the lower gear would be above gear_up_rpm - margin. Normal driving is unchanged.
GEAR_DOWN_MARGIN_RPM= 300.0  # No-slip rpm after a downshift must be < gear_up_rpm - this.
GEAR_LEARN_MIN_STEPS= 10     # Learn a ratio only after this many steps in the same gear (clutch closed).
GEAR_LEARN_MIN_SPEED= 20.0   # km/h, learn a ratio only above this speed.
GEAR_LEARN_RATE= 0.2         # Weight of a new sample in the ratio's running average.

# == Driver parameters (spec 0008; values from CMA-ES run22b, spec 0040) ==
# Every tunable number of drive_example() lives here. Override any subset with
# --params <file.json>. params/run22b_best.json = these values (+ client_resync 1, spec 0039):
# the reactive part is run7b (spec 0022); the track map / planned line / path tracking (specs 0024,
# 0026, 0027, 0029, 0033) are on, the stored track map database (spec 0030,
# map_db 2) drives the plan from lap 1 once the track is recognised, the
# vertical profile caps of the recognised track (spec 0032) and the low-speed grip model (spec 0036) are on.
# run20b_best.json, run19a_best.json, run18a_best.json, run16_best.json, run7b_best.json, run4_best.json and
# run3_best.json = previous defaults (specs 0035, 0034, 0031, 0028, 0022, 0018, 0015); params/default.json =
# the hand-tuned spec 0008 baseline (training reference). Units: speeds km/h, distances m.
DEFAULT_PARAMS= {
    # -- Target speed from the track range finders --
    'v_max': 331.56478015209103,             # km/h, upper clamp of the target speed.
    'v_min': 50.0,              # km/h, lower clamp of the target speed while on track.
    'v_corner': 128.2933368265846,           # km/h, speed we want to have when reaching the obstacle seen ahead.
    'decel': 25.761947644520596,              # m/s^2, assumed braking deceleration in v^2 = v_corner^2 + 2*decel*d.
    'dist_margin': 18.928203991516817,        # m, safety margin subtracted from the free distance ahead.
    'ahead_halfwidth': 3,       # int, distance ahead = max(track[9-k .. 9+k]) (k=2 -> +-1 deg).
    'curv_speed_gain': 0.012827017661897134,     # km/h subtracted per degree of the longest-ray direction (0 = off).
    # -- Throttle / brake --
    'accel_gain': 0.12918126709684677,          # throttle per km/h below (target + brake_hyst).
    'brake_gain': 0.0902501844840245,          # brake per km/h above target (10 km/h over -> full brake).
    'brake_hyst': 2.0,          # km/h, dead band above target before braking starts.
    'wheel_radius_front': 0.3024,  # m, car1-ow1 front wheel (12" rim + 150 mm tyre).
    'wheel_radius_rear': 0.3151,   # m, car1-ow1 rear wheel (13" rim + 150 mm tyre).
    'abs_slip': 0.072762380563125,           # ABS: wheel slip (v_car - v_wheel)/v_car above which brake is reduced.
    'abs_gain': 4.278160793422327,          # ABS: brake *= 1 - abs_gain*(slip - abs_slip), clipped to 0..1.
    'abs_min_speed': 10.0,      # km/h, ABS is off below this speed.
    'tcs_slip': 0.18,           # TCS (spec 0053, was 0.0662): rear slip (v_wheel - v_car)/v_car above which throttle is reduced.
    'tcs_gain': 6.072051532427891,          # TCS: accel *= 1 - tcs_gain*(slip - tcs_slip), clipped to 0..1.
    'tcs_min_speed': 10.0,      # km/h, TCS is off below this speed (lets the car launch).
    'tcs_lat': 2.0,             # spec 0053: > 0 -> the slip allowed is sqrt(tcs_slip^2 - (tcs_lat*rear side slip)^2),
    'tcs_lat_min': 0.066,       # at least this (total slip of the tyre; the grip peaks near 0.2). 0 -> tcs_slip always.
    # -- Steering (steer > 0 = left) --
    'steer_angle_gain': 1.5969074150131277,  # steer per rad of 'angle' (old value 15/PI).
    'steer_pos_gain': 0.15992568152446754,     # steer per unit of trackPos (pulls to the centre).
    'steer_ray_gain': 2.9998763135355535,    # steer per rad toward the longest range finder (0 = off).
    # -- Gears (by rpm; car1-ow1 rev limiter 18700) --
    'gear_up_rpm': 18700.0,     # shift up above this rpm (the limiter is at 18700; spec 0053, was 18594).
    'gear_down_rpm': 10942.09844436409, # shift down below this rpm.
    'gear_max': 6,              # int, highest gear used (1..6).
    # -- Off-track recovery (|trackPos| > 1) --
    'offtrack_speed': 80.10220445364011,     # km/h, target speed cap while off track.
    'offtrack_pos_gain': 0.11697831741142134, # steer per unit of trackPos while off track (replaces steer_pos_gain).
    # -- Stuck recovery (reverse) --
    'stuck_speed': 5.0,         # km/h, |speedX| below this counts as not moving.
    'stuck_angle': 0.5236,      # rad (30 deg), |angle| above this counts as badly turned.
    'stuck_steps': 100,         # int, steps (~2 s) not moving + turned before reversing.
    'reverse_steps': 100,       # int, steps to drive in reverse gear.
    'reverse_accel': 0.5,       # throttle while reversing.
    'reverse_steer_gain': 1.0,  # steer = -gain*angle while reversing (inverted).
    # Turned round with another car at the nose (spec 0053, jam_step()): back off instead of pushing it.
    'jam_steps': 15,            # int, > 0: steps slow + turned with a car in front before backing off. 0 = off.
    'jam_wait': 50,             # int, the same not turned (behind a standing car); also the wait with cars on both sides.
    'jam_dist': 6.5,            # m, centre distance of the car in front (+-40 deg) / behind that counts as touching.
    'jam_speed': 20.0,          # km/h, |speedX| below this counts as slow here (half of it if not turned).
    'jam_rev': 75,              # int, backing off at most this many steps,
    'jam_clear': 14.0,          # m, or until the car in front is this far away.
    'spin_vmax': 20.0,          # km/h, > 0: turned round by more than spin_angle -> target speed at most this (spec 0048:
    'spin_angle': 1.0,          # rad, after a spin the car drove across the track at full throttle into the wall, again
                                # and again; slowly it turns on a tighter circle). spin_vmax 0 = off (spec 0047).
    # -- Damage avoidance (spec 0019). Neutral values (= mechanism off) are given
    #    per parameter; since spec 0022 decel_low, brake_rate_max and brake_max_hs
    #    are at "off", the wall guard is on (edge_pos < 1). --
    # Speed-dependent braking: decel(v) = decel_low + k*v^2 below decel_ref_speed
    # (aero downforce grows with v^2), = decel above it; k makes it continuous.
    # Integrated exactly in braking_speed(). decel_low >= decel -> constant decel (off).
    'decel_low': 39.94608799677659,          # m/s^2, assumed braking deceleration at standstill.
    'decel_ref_speed': 280.07236207655575,   # km/h, speed from which the full 'decel' is reached.
    # Wall guard: on track with edge_pos < |trackPos| <= 1 and moving outward,
    # s = (|trackPos| - edge_pos) / (1 - edge_pos) in 0..1. edge_pos >= 1 -> off.
    'edge_pos': 0.9131387794759882,            # |trackPos| above which the guard acts.
    'edge_speed_drop': 79.80436524825863,    # km/h, target speed <= speedX - edge_speed_drop*s (brakes).
    'edge_steer_gain': 0.928080640455995,     # extra steer toward the centre per unit of s.
    'edge_vmin': 30.0,          # km/h, > 0: the guard never brakes below this (spec 0048: slow at the edge it braked to a
                                # standstill and stayed there, the line held the car at the edge). 0 = no floor.
    # High-speed brake smoothing (less nose dive -> less bottoming out).
    # Above brake_smooth_speed: brake <= brake_max_hs and brake rises by at most
    # brake_rate_max per step (release is immediate). Both >= 1.0 -> off.
    'brake_smooth_speed': 249.13340557843895,  # km/h, smoothing acts above this speedX.
    'brake_rate_max': 1.0615408413913392,      # max brake increase per step (~20 ms).
    'brake_max_hs': 1.0898626391115014,        # brake cap above brake_smooth_speed.
    # -- Per-corner speed (spec 0020; on since spec 0022). --
    # Corner speed from geometry: R = centre-line radius of the tightest corner
    # seen by the range finders (corner_radius()); the speed to reach at the
    # obstacle ahead becomes v_geo = 3.6*sqrt(corner_k*R) + corner_offset (km/h,
    # clipped to v_min..v_max) instead of v_corner. corner_k <= 0 -> off.
    'corner_k': 27.97223988815476,            # m/s^2, lateral acceleration assumed in corners (v^2 = k*R).
    'corner_offset': -29.844211003877362,       # km/h added to v_geo.
    # Learning over laps: a "bad event" (damage grew, |trackPos| > learn_edge_pos
    # or |angle| > learn_slip_angle) at distFromStart p and speed v sets a speed
    # cap v - learn_down on the bins of [p - learn_back, p]; the target speed
    # then respects the caps ahead with the braking model. learn_down <= 0 -> off.
    'learn_down': 17.08222693070614,          # km/h, cap = speed at the event - learn_down.
    'learn_up': 13.256825056448495,            # km/h, caps without an event during a lap rise by this at the line.
    'learn_back': 41.46888542881467,         # m, distance before the event that gets the cap too.
    'learn_bin': 10.593143782376615,          # m, length of one distFromStart bin.
    'learn_edge_pos': 1.106377565036159,      # |trackPos| above this is a bad event.
    'learn_slip_angle': 0.8644889648368502,   # rad (~50 deg), |angle| above this is a bad event.
    # Contacts are not track errors (spec 0044, contact_observe()): damage that grows while a car is
    # (or within learn_contact_steps was) nearer than learn_contact_dist is a contact and is no event of
    # the lap learning (learn_observe()) nor of the plan's grip factors (map_observe()); for
    # learn_contact_hold steps after a contact the edge / angle / slip events are not learned either
    # (pushed off line); with learn_contact_lap they cap the speed of the current lap only.
    # No car near (solo: sensor 200) -> nothing changes. learn_contact_dist <= 0 -> off.
    'learn_contact_dist': 6.0,  # m, centre distance of the nearest car (sensor 'opponents') counted as near.
    'learn_contact_steps': 10,  # steps a car seen near still counts (damage may show a step later).
    'learn_contact_hold': 100,  # steps after a contact in which no event is learned.
    'learn_contact_lap': 1.0,   # > 0.5 -> such events still cap the speed as before, but only until the
                                # start line (backs off right after a contact; later laps are free).
    # -- Lateral grip (spec 0023). Body slip angle beta = atan2(speedY, speedX)
    #    (deg, car frame, > 0 = sliding to the left), used only above
    #    SLIP_MIN_SPEED. With speedX > 0, |beta| < 90, so any threshold >= 90
    #    can never fire (off). All three mechanisms default to off. --
    'learn_beta': 90.0,         # deg, |beta| above this is a bad event for the learning (>= 90 -> off).
    # Slip control: |beta| > slip_beta -> accel *= clip(1 - slip_accel_gain*(|beta| - slip_beta), 0, 1),
    # brake *= clip(1 - slip_brake_gain*(|beta| - slip_beta), 0, 1). slip_beta >= 90 -> off.
    'slip_beta': 90.0,          # deg, slip angle above which throttle/brake are reduced.
    'slip_accel_gain': 0.1,     # throttle cut per deg over slip_beta.
    'slip_brake_gain': 0.0,     # brake cut per deg over slip_beta (<= 0 -> brake untouched).
    # Steer lock -> slow down: on track, |raw steer| (before the -1..1 clip) >
    # steer_sat -> target speed <= max(SLIP_MIN_SPEED, speedX - steer_sat_drop*(|raw| - steer_sat)).
    # steer_sat_drop <= 0 -> off.
    'steer_sat': 1.0,           # |raw steer| above which the car cannot follow the line.
    'steer_sat_drop': 0.0,      # km/h below the current speed per unit of raw steer over steer_sat.
    # -- Racing line (spec 0024): outside - apex - outside. The centring term
    #    becomes steer -= steer_pos_gain*(trackPos - line_pos), line_pos (trackPos
    #    units, > 0 = left) follows a target from corner_ahead(): approach (corner
    #    start within line_lead m) -> -turn*line_out, in the arc -> +turn*line_in,
    #    after the arc for line_exit_len m -> -turn*line_exit, else 0. turn = +1
    #    for a left corner. |target| <= min(line_max, edge_pos - LINE_EDGE_MARGIN),
    #    line_pos moves by at most line_rate per step. line_out = line_in =
    #    line_exit = 0 -> line_pos = 0 (off, the driver is unchanged). On since spec 0028
    #    (also on lap 1; line_lead/rate/max/r_max/exit_len are shared with the map line). --
    'line_out': 0.6410745103547995,            # target |trackPos| on the outside before the corner.
    'line_in': -0.12700644238791226,             # target |trackPos| on the inside (apex) in the arc.
    'line_exit': 0.3129857632324395,           # target |trackPos| on the outside after the arc.
    'line_lead': 55.553706831021124,          # m, approach phase starts this far before the corner start.
    'line_exit_len': 1.0355788182267158,      # m driven after the arc that keep the exit target.
    'line_rate': 0.056088095129283165,          # max change of line_pos per step (0.02 -> 1.0 per second).
    'line_max': 0.7879405341280432,            # upper clamp of |target|.
    'line_r_max': 656.4442492708384,        # m, only corners tighter than this get a line.
    # -- Track map and planned speed / line (spec 0026). Every step the range
    #    finders give the centre-line curvature kappa (1/m, > 0 = left) a few
    #    metres ahead; it is averaged into bins of distFromStart. From the second
    #    lap line crossing (track length known, map covered) a plan is made once
    #    per lap: v_lim = sqrt(f*map_mu / (|kappa| - f*map_aero)) (lateral grip
    #    map_mu + map_aero*v^2, f = per-bin grip factor learned over laps), then a
    #    backward braking pass (braking_speed(), spec 0019) -> v_plan(s). The
    #    target speed becomes v_plan(dfs + map_lead) clipped to
    #    reactive - map_below .. reactive + map_margin (reactive = spec 0008/0020 target).
    #    map_on <= 0.5 -> off (nothing runs, the driver is unchanged). On since spec 0028. --
    'map_on': 1.0,              # > 0.5 -> map + plan on (float so CMA-ES can toggle it).
    'map_mu': 21.605415926890025,             # m/s^2, lateral grip at zero speed in the planned corner speed.
    'map_aero': 7.5007466980601036e-06,            # 1/m, grip growth with v^2 (downforce): a_lat = map_mu + map_aero*v^2.
    'map_bin': 2.5,             # m, length of one map bin along distFromStart.
    'map_smooth': 2.7881539704762197,          # m, moving-average window over the curvature bins (0 = none).
    'map_peak': 2.638159630624688,            # m, corner limit of a bin uses the max |kappa| of the bins within +-this
                                # (the samples still blur an arc start / end by a few metres).
    'map_live_tol': 0.0880465937710444,        # laps 2+: a curvature sample seen now that is tighter than the plan's
                                # curvature there by more than this fraction -> brake for it
                                # (min of plan and live speed); >= MAP_LIVE_OFF -> no live check.
    'map_lead': 0.14574694755408227,            # m, the plan is read this far ahead of the car.
    'map_margin': 67.07012181555112,         # km/h, planned target may exceed the reactive target by at most this.
    'map_below': 8.533186805168777,         # km/h, planned target may be below the reactive target by at most this.
    'map_accel': 0.0,           # m/s^2, forward (acceleration) pass of the plan; <= 0 -> no forward pass.
    'map_learn_up': 0.034890847139014546,       # per lap, grip factor *= 1 + this where the car was clean at the planned limit.
    'map_learn_down': 0.039439346230682334,     # per lap, grip factor *= 1 - this around a slip / edge / damage event.
    'map_learn_win': 88.72889344784144,      # m, bins within +-this of an event get the lower grip factor.
    'map_slip_beta': 4.947093291531129,      # deg, |slip angle beta| above this is an event for the grip factor.
    'map_edge_pos': 0.9895038652776846,        # |trackPos| above this is an event for the grip factor.
    # Racing line from the map: corners = runs of bins with |kappa| > 1/line_r_max;
    # line_lead m before -> -turn*map_line_out, turn-in -> apex (max |kappa|) ->
    # +turn*map_line_in, arc end -> -turn*map_line_exit for line_exit_len m.
    # Clamp/rate as in spec 0024 (line_max, edge_pos, line_rate). All 0 -> no map line.
    'map_line_out': 0.4603550330868729,        # target |trackPos| on the outside before turn-in.
    'map_line_in': 0.06310782418312694,         # target |trackPos| on the inside at the apex.
    'map_line_exit': 0.2837359731315426,       # target |trackPos| on the outside after the arc.
    # -- Planned line + path tracking (spec 0027, needs map_on). With a plan
    #    (laps 2+) a minimum-curvature line is fitted inside the mapped track
    #    (path_line()), its speed profile comes from a speed-dependent grip model
    #    (lateral a(v) = path_grip*f*min(path_a0 + path_a2*v^2, path_amax), braking
    #    b(v) = min(path_b0 + path_b2*v^2, path_bmax), friction ellipse path_ellipse)
    #    and replaces the plan speed of spec 0026; the steering follows the line
    #    (path_steer(): curvature feed-forward + pure-pursuit correction). Off
    #    track / no plan -> the reactive steering of spec 0008/0026.
    #    path_on <= 0.5 -> off (nothing runs, the driver is unchanged). Values of
    #    path_margin/grip/ldt/us/err_max/exit: tuned in TORCS (spec 0027, PERUN quick runs),
    #    best with map_margin 10 and map_below 5. On since spec 0028 (values from run16). --
    'path_on': 1.0,             # > 0.5 -> line + path tracking on (only with map_on > 0.5).
    'path_margin': 2.2895520490697083,         # m, the line keeps this far from each track edge (car centre).
    'path_a0': 4.731179194251773,             # m/s^2, lateral grip at zero speed (measured 8 + 0.014*v^2).
    'path_a2': 0.01953790530467099,           # 1/m, lateral grip growth with v^2 (downforce); corners gentler than
                                # |kappa| = path_grip*path_a2 are limited only by path_amax (R > 76 m at run16 values).
    'path_amax': 55.03384452126225,          # m/s^2, cap of the lateral grip (no data above 160 km/h).
    'path_grip': 0.7030870710336911,          # multiplier of the lateral grip model (safety / CMA-ES knob, search 0.5-1.5).
    'path_b0': 36.615936769606606,            # m/s^2, braking deceleration at zero speed (search 6-40).
    'path_b2': 0.0031309427336344295,           # 1/m, braking deceleration growth with v^2.
    'path_bmax': 25.909377050518543,          # m/s^2, cap of the braking deceleration (search 10-60; with
                                # path_b0 > path_bmax, as in run16, the plan brakes at a constant path_bmax).
    'path_ellipse': 0.8798657940998814,        # 0..1, braking in a corner uses 1 - e + e*sqrt(1 - (a_lat/a_max)^2) of b(v).
    'path_acc0': 0.0,           # m/s^2, forward (traction) pass: a = min(path_acc0, path_power/v) - drag;
                                # <= 0 -> no forward pass (the target is a limit, the car accelerates anyway).
    'path_power': 400.0,        # W/kg (m^2/s^3), power / mass of the traction model.
    'path_ld0': 17.651685464291667,            # m, pure-pursuit look-ahead at zero speed.
    'path_ldt': 0.1767173430363514,            # s, look-ahead grows by this times the speed (m/s).
    'path_ff': 0.9493853765712972,             # weight of the planned-curvature feed-forward (0 = plain pure pursuit).
    'path_ff_t': 0.10001517583344627,           # s, the feed-forward curvature is read this far ahead (speed * this).
    'path_us': 0.0035115911357348458,           # rad per m/s^2 of lateral acceleration added to the wheel angle (understeer).
    'path_slip': 0.04221291660687177,           # rad added to the wheel angle at the lateral grip limit of the model
                                # (times v^2*k / a(v), clipped to +-1.5): tyre slip angle.
    'path_err_max': 10.237536854911124,        # m, the tracked lateral error is capped at this: a larger offset of the
                                # car from the line becomes a line offset that fades over path_blend
                                # (a small cap hides the error from the steering: 1 m lost the car in TORCS;
                                # search 0.5-12).
    'path_blend': 46.38973472296083,         # m, distance over which an offset to the line fades (e^-1): joining
                                # the line on lap 2, after a slide, when a new plan replaces the old one.
    'path_exit': 0.0,           # (spec 0053, was 0.078) throttle *= 1 - path_exit*(1 - sqrt(1 - r^2)) on the line, r = lateral
                                # grip used on the planned curve (friction ellipse; 0 = off: in TORCS it
                                # left the car coasting through long corners).
    # -- Path tracking v2 (spec 0029, only while following the planned line). The
    #    defaults are neutral (the driver is exactly run16). e = lateral error to the
    #    commanded line (m, > 0 = car left of it), he = heading error (rad, > 0 = car
    #    points left of it), v in m/s. --
    # Steering feedback (Stanley-like, on top of the pure pursuit, whose own pull-back
    # is weak: ~2*e/Ld^2, 0.7 deg of wheel for 2 m at Ld 30 m):
    # wheel angle -= atan(path_fb_e*e / (v + PATH_FB_V0)) + path_fb_h*he. 0 -> off.
    'path_fb_e': 0.024200734762093994,           # 1/s, lateral error gain (Stanley k).
    'path_fb_h': 0.33812279245546734,           # heading error gain (wheel rad per rad).
    'path_steer_max': -0.036231097721256045,      # rad, wheel angle kept within this of the angle of the planned curvature at
                                # the car (atan(wheelbase*k) + path_us*v^2*k): no lock past the tyre peak. <= 0 -> off.
    # Error speed limiter: ep = e + v*sin(he)*path_err_t (predicted error), times
    # path_err_in if it is to the inside of the planned curve; |ep| > path_err_slow ->
    # target <= max(SLIP_MIN_SPEED, speedX - path_err_drop*(|ep| - path_err_slow)).
    # path_err_drop <= 0 -> off.
    'path_err_slow': 4.181846227387139,       # m, error above which the car slows down.
    'path_err_drop': -2.3798786342733074,       # km/h below the current speed per m of error over path_err_slow.
    'path_err_t': 0.23994983881488047,          # s, the error is predicted this far ahead from the heading error.
    'path_err_in': 0.7754338658332393,         # weight of an error to the inside of the planned curve (0 = only outside counts).
    # Braking toward slow corners of the plan: the reactive floor of the target
    # (reactive - map_below) let the car reach hairpins 20-37 km/h above the plan.
    'path_brake_t': 0.009440970915654918,        # s, the plan speed is also read v*this ahead (min of both: brakes earlier,
                                # does not accelerate earlier); also the reaction time of the check below.
    'path_chk_b': -2.308307493160728,          # m/s^2, brake check: for every plan bin ahead within the braking distance
                                # (d m ahead, speed v_c) target <= sqrt((v_c + path_chk_margin)^2 +
                                # 2*path_chk_b*max(0, d - v*path_brake_t)), applied after the reactive
                                # floor (it overrides it; d = 0 -> plan + margin here). <= 0 -> off.
    'path_chk_margin': 23.14051343859212,     # km/h, the car may be this much faster than the plan at any point.
    # -- Path tracking accuracy (spec 0033). Logs of 15 tracks: the car runs 1.5-2 m
    #    inside the planned line in corners: path_us + path_slip add ~1 deg more wheel than
    #    the tyres need and the pull-back of the pure pursuit (~2*e/Ld^2, Ld ~ 33 m) is weak.
    #    Neutral values: path_ld_k 0, path_ub_rate 0 (off). On since spec 0035. --
    'path_ld_k': -40.70528247458511,           # m, look-ahead in corners: Ld /= 1 + path_ld_k*|k|, k = largest planned
                                # curvature between the car and Ld ahead (>= PATH_LD_MIN). 0 -> off.
    'path_ub_rate': -4.7772773954706234e-05,        # rad/(m/s^2) per m*s: online correction ub of the understeer term, wheel angle
                                # -= ub*v^2*k (k = planned curvature at the car); ub grows with the error to the
                                # inside of planned corners (weighted by v^2*|k| / PATH_UB_AREF), shrinks with
                                # the error to the outside, kept over laps. 0 -> off.
    'path_ub_max': 0.005078640295707625,       # rad/(m/s^2), |ub| cap.
    # -- Low-speed grip of the plan (spec 0036). Logs of 20 tracks: in corners below 120 km/h the car
    #    holds 25-27 m/s^2 (p98) where the plan's model gives 4-13, so the plan was 40-50 % too slow
    #    there (the reactive floor hid it). Second grip model ("mechanical + aero", times the grip
    #    factor f only): the plan uses max(path_grip*f*min(a0 + a2*v^2, amax), f*min(path_mech +
    #    path_mech2*v^2, amax)) in the corner speed, the braking ellipse, the exit throttle and the
    #    slip term of the steering. Neutral: path_mech 0, path_mech2 0 (off). --
    'path_mech': 11.130962200820814,           # m/s^2, lateral grip of the second model at zero speed (0 -> off).
    'path_mech2': 0.008374434972853602,          # 1/m, its growth with v^2.
    # TCS rise limit (spec 0036): after a TCS cut the throttle rises by at most tcs_rate per step
    # (logs: in 1st gear the cut and full throttle alternate every step, slip 0.03 <-> 0.24). >= 1 -> off.
    'tcs_rate': 0.5482143409976974,
    # Re-sync after a server timeout (spec 0038, not a driving parameter): the server sends the next
    # sensors only after it has read an answer or given up waiting (timeout: the previous action is
    # repeated). So a newer sensor packet already waiting when the answer is ready means the server
    # timed out: that answer would be applied one step late, and every later one too. > 0.5 -> such an
    # answer is not sent, the next one reaches the server in time (one repeated action, no lasting
    # delay). Without timeouts nothing changes. 0 -> off (before spec 0039). On since spec 0039.
    'client_resync': 1.0,
    # Second re-sync, by the echo of the gear (spec 0046, EchoSync): a timeout whose late answer was sent
    # before the next sensors came is not seen by client_resync (a server running in real time sends
    # them only at its next 20 ms step). The answer then stays in the server's queue and every later
    # one is applied a step late. The delay shows at gear shifts (the new gear normally comes with the
    # next sensors); a shift d steps late -> the next d answers are not sent, the queue runs empty and
    # the delay is gone. Shifts on time -> nothing changes. <= 0.5 -> off.
    'echo_resync': 1.0,
    # -- Track map database (spec 0030, needs map_on). maps/track_maps.json (next to
    #    this file, built by tools/build_track_maps.py from the TORCS track files) holds
    #    the centre-line curvature of every TORCS track. On lap 1 the curvature samples
    #    of the range finders (map_add()) are compared with every track of the file at
    #    the same distFromStart (and the lap length at the start line must match); once
    #    one track fits clearly better, the plan (speed + line, specs 0026/0027) is made
    #    from its exact map, so it is used from lap 1 instead of lap 2. The fit keeps
    #    being checked; a mismatch drops the database plan (the driver is as before).
    #    map_db <= 0.5 -> off (nothing runs, the driver is unchanged). --
    'map_db': 2.0,              # > 0.5 -> recognise the track; > 1.5 -> plan from the database on every lap
                                # (else lap 1 only: laps 2+ use the driver's own map, the database
                                # plan only if the own map gives no plan).
    'map_db_dist': 103.07645204036493,       # m driven after the start line before the track is decided.
    'map_db_tol': 0.029834442791283583,         # rad, RMS heading error of a sample (curvature * span) that still counts as
                                # a fit; MAPDB_FAIL_K times this over a MAPDB_WIN m window -> mismatch.
    'map_db_grip': 0.8713217477253279,         # grip factor of plans from the database map (times the learned factor f):
                                # the exact map has sharper short arcs than the own map the plan
                                # parameters were tuned on, < 1 slows its corners down.
    'own_grip': 1.0,            # spec 0052: grip factor of plans from the driver's own map (times the learned factor f),
                                # as map_db_grip for the database map; 1 -> as before. The plan parameters are tuned
                                # with the database plan (map_db_grip < 1): the own map alone asks ~7 % more speed.
    'own_grip_n': 0,            # > 0 -> own_grip only for the first this many plans from the own map (0 = all).
    # -- Spec 0032 (neutral values: learn_plan_w 1, map_vert_a/crest/lead 0 = run18a). On since spec 0034. --
    # Learned caps (spec 0020) while following the planned line: v_target -=
    # learn_plan_w*(v_target - v_learn) if v_learn is lower (1 = full cap, as before; 0 = ignored).
    'learn_plan_w': 0.9522812691507985,
    # Vertical profile of the recognised track (database 'z', spec 0032): vertical curvature
    # kv = (z(s+w) - 2 z(s) + z(s-w)) / w^2 (w = map_vert_w, > 0 = sag / dip, < 0 = crest) of the
    # centre line; in a sag v^2*kv <= map_vert_a (the suspension bottoms out: SimCarCollideZ
    # damage), on a crest v^2*|kv| <= map_vert_crest (the car takes off), approached with
    # braking_speed(). Only while the recognised database track fits and a plan is in use. 0 -> off.
    'map_vert_a': 56.64020665592061,          # m/s^2, highest vertical acceleration allowed in a sag (0 = off).
    'map_vert_crest': 27.364936153379688,      # m/s^2, highest downward acceleration allowed over a crest (0 = off).
    'map_vert_w': 2.0047524350217176,          # m, half width of the second difference of z (TORCS profile steps are 2-20 m).
    'map_vert_lead': 51.2941865979914,       # m, the cap speed is reached this far before the capped bin (braking done before it).
    'map_vert_cr_k': 0.004,     # 1/m, spec 0052: a crest cap only if the track curvature somewhere within map_vert_cr_d m of
    'map_vert_cr_d': 100.0,     # the crest reaches this (taking off over a straight crest is harmless). 0 -> every crest
                                # (as before spec 0052).
    'map_vert_cr_x': 0.0,       # > 0 -> a straight crest keeps a cap, with map_vert_crest times this (0 = no cap).
    # -- Own vertical profile (spec 0052, without the database: map_db 0 or an unknown track). The slope of the road
    #    is seen as speedZ / speedX; its change over +-own_vert_w m is the vertical curvature kv of the own map bins
    #    (all laps so far). From lap 2 on, with a plan from the own map, sags / crests ahead are capped as with the
    #    database profile: v^2*kv <= own_vert_a in a sag, v^2*|kv| <= own_vert_crest over a crest (map_vert_lead,
    #    braking_speed()). own_vert <= 0.5 -> off (nothing runs). --
    'own_vert': 0.0,            # > 0.5 -> on.
    'own_vert_w': 5.0,          # m, half width of the slope difference (the estimate is a smoothed profile).
    'own_vert_a': 25.0,         # m/s^2, highest v^2*kv allowed in a sag (0 = no sag caps).
    'own_vert_crest': 0.0,      # m/s^2, highest v^2*|kv| over a crest (0 = no crest caps).
    'own_vert_cr_k': 0.0,       # 1/m, > 0 -> crest caps only where the own map turns this much within map_vert_cr_d m.
    # -- Prepared corrections of known tracks (spec 0049, tune_bins()). maps/track_tune.json (built by
    #    tools/tune_tracks.py from many solo races) holds for a track of the database a few points along the lap
    #    with a grip factor (corner speed), a braking factor and a change of path_margin. They act only on plans
    #    from the database map (map_db 2) of a recognised track that has an entry; any other track is
    #    driven as before. map_tune 0 -> off (spec 0048 as is). --
    'map_tune': 1.0,            # 0..1, weight of the corrections (1 = as prepared, 0.5 = half way from spec 0048).
    'map_tune_k': 0.97,         # safety: grip factor of corrected plans times this (0.97 = 3 % less grip asked),
                                # times 'k' of the track's entry if it has one (spec 0050).
    'map_tune_up': 0.0,         # map_learn_up times this on a corrected track (it is at the limit already: the
                                # learning may only lower the grip after errors and take that back).
    'map_tune_q': 1.0,          # > 0.5 -> while the line is shifted for another car (rival_observe()) the speeds of a
                                # corrected track are those of spec 0048 on the same line where the corrected ones are
                                # higher: they were found for the line without a shift.
    'map_tune_solo': 1.0,       # > 0.5 -> spec 0059: no other car seen until the plan is ready (solo_observe()) -> the faster
                                # entry 'solo' of the track is used, if it has one, to the end; 0 = always the entry for races.
    # -- Opponents (spec 0041, opp_step()). The 'opponents' sensor (36 sectors of 10 deg, distance of
    #    the nearest car between centres) is turned into cars in the track frame: along-track distance
    #    ds (m, > 0 = ahead), an interval of lateral positions (the sector is 10 deg wide, so a car far
    #    ahead could be anywhere in it; the interval is narrowed over steps) and a closing speed (change
    #    of the distance between steps, filtered). Then: (A) a car ahead in the lane we are going to
    #    drive limits the target speed so that we can stop behind it even if it brakes; (B) a slower car
    #    ahead on our line is overtaken by shifting our line sideways (where there is room, not before a
    #    slow corner); (C) no move toward a car alongside; (D) more distance in the first opp_start_dist m.
    #    Without a car within opp_range (solo race: every sector 200) nothing runs, the driver is
    #    unchanged. opp_on <= 0.5 -> off. --
    'opp_on': 1.0,              # > 0.5 -> opponent logic on.
    'opp_range': 150.0,         # m, cars farther than this (centre distance) are ignored (sensor range 200).
    'opp_len': 5.0,             # m, centre distance along the track at which two cars in line touch (car length).
    'opp_lane_w': 2.4,          # m, a car ahead whose lateral centre distance to our path is below this is in our lane.
    'opp_gap': 2.0,             # m, bumper gap kept behind a car in our lane at standstill.
    'opp_decel': 20.0,          # m/s^2, deceleration assumed for both cars in the following limit.
    'opp_tgap': 0.15,           # s, reaction time of the following limit (= time gap behind a car at the same speed;
                                # only for a car whose best lateral estimate is in our lane).
    'opp_filt': 0.3,            # weight of a new sample in the filtered closing speed (per step).
    'opp_pass': 1.0,            # > 0.5 -> overtaking (lateral offset of our line) on.
    'opp_pass_dist': 120.0,     # m, a slower car on our line closer than this ahead is overtaken.
    'opp_pass_cl': 1.0,         # m/s, closing speed above which a car ahead counts as slower.
    'opp_pass_w': 3.2,          # m, lateral centre distance to the overtaken car.
    'opp_edge': 1.5,            # m, our car centre stays this far inside a track edge while the line is shifted.
    'opp_q_rate': 3.0,          # m/s, highest rate of change of the line offset (spec 0054, was 2).
    'opp_pass_look': 150.0,     # m, slow corner = the planned speed within this distance ahead is below
    'opp_pass_vfrac': 0.6,      # this fraction of the current speed; an overtake that would not be done
                                # before it (at the closing speed now) is not started / is given up.
    'opp_commit': 8.0,          # m, an overtake with the other car less than this ahead is not given up.
    'opp_side_len': 6.0,        # m, a car within +-this along the track is alongside.
    'opp_side_w': 2.6,          # m, the line is kept at least this lateral centre distance from a car alongside.
    'opp_start_dist': 300.0,    # m of distRaced from the start with more caution:
    'opp_start_k': 1.0,         # opp_tgap times this (1 = no change: longer gaps lost time in tests),
    'opp_start_w': 0.5,         # m added to opp_lane_w and opp_side_w.
    # -- Offset line speed (spec 0043, opp_step()). The plan's speed is for the racing line; with the line
    #    shifted by q (overtake / way back) the path through a corner is tighter on the inside. (Q) While
    #    q or its target is not 0, the planned line ahead is shifted by the predicted offset (q moving to
    #    its target at the rate of the offset), its curvature taken from the shifted nodes, and where it is
    #    tighter than the planned line the corner speed of the plan's grip model (path_vlim(), grip factor f
    #    times opp_ql_grip) is approached with the plan's braking: one more limit of the target speed.
    #    (P) An overtake that the slow corner rule of spec 0041 would stop goes on if, over opp_ql_look m
    #    ahead, our time on the shifted line (plan speed, the cap above, at most our speed now) beats the
    #    car ahead (same profile times its speed / ours now) by its distance + opp_len + opp_gap +
    #    opp_ql_need. (R) Smoother offset: opp_q_acc limits the change of the offset rate, opp_q_v0 slows
    #    the way back to the racing line at speed. Without a car and with q = 0 nothing runs (solo unchanged). --
    'opp_ql': 1.0,              # > 0.5 -> (Q) on (needs the planned line, spec 0027).
    'opp_ql_pass': 0.0,         # > 0.5 -> (P) on (needs the planned line). Off: no clear gain in races (spec 0043).
    'opp_ql_grip': 1.2,         # factor on the grip factor f in the corner speed of the shifted line (spec 0054, was 1.15).
    'opp_ql_t': 0.1,            # s, reaction time before braking for the shifted line (distance v*this).
    'opp_ql_look': 200.0,       # m, window of the overtake estimate (P).
    'opp_ql_need': 15.0,        # m, extra gain over the overtaken car's distance + opp_len + opp_gap required in (P).
    'opp_q_acc': 0.0,           # m/s^2, highest change of the offset rate (S-shaped moves). <= 0 -> off.
    'opp_q_v0': 0.0,            # km/h, the way back to the racing line (|target| < |q|) moves at most at
                                # opp_q_rate * opp_q_v0 / speed above this speed. <= 0 -> off.
    # -- Opponent net (spec 0042, opp_step()): a small MLP on compact opponent features corrects the
    #    target line offset of the overtake and the following limit and may cap the target speed.
    #    Its weights are the params opp_nn_w000 ... (added below the OPP_NN_* constants, all 0 =
    #    no correction = spec 0041). Manual safety stays: track edge (opp_edge), no move toward a car
    #    alongside, bounded outputs. opp_nn <= 0.5 -> off (spec 0041 as is). --
    'opp_nn': 0.0,              # > 0.5 -> opponent net on.
    # -- Free pace in traffic (spec 0045, opp_step(), needs the planned line). A car ahead changes our speed
    #    and line only when it is an obstacle in time, not in metres: (A) its pace ratio rho = its speed /
    #    the speed we will have at its place, so a car that only slows down for a corner we brake for too is
    #    not "slower"; we catch it in tc = (our time to its tail) / (1 / rho - 1) s. An overtake (line offset)
    #    starts when tc < opp_fr_tc or the following limit holds us back. (B) The following limit brakes as
    #    late as possible behind the expected motion of the car ahead (its speed now, braking for the corners
    #    of our plan at opp_fr_lead_b). (C) An overtake that does not come closer is given up for a while.
    #    (D) The bounds from cars alongside move at a limited rate instead of jumping. opp_free <= 0.5 ->
    #    everything below off (spec 0044 as is). (B) and (D) are on; (A) and (C) are off: no gain on top of
    #    them in races (tested: opp_fr_tc 3, opp_fr_q_rate 4, opp_fr_pass_w 2.8, opp_fr_give 3). --
    'opp_free': 1.0,            # > 0.5 -> the parts below on.
    'opp_fr_tc': 0.0,           # s, (A) overtake starts when we catch the car within this. <= 0 -> rule of spec 0041.
    'opp_fr_b': 22.0,           # m/s^2, (B) our braking in the following limit. <= 0 -> limit of spec 0041.
    'opp_fr_lead_b': 15.0,      # m/s^2, (B) the car ahead is expected to brake this hard for corners,
    'opp_fr_lead_k': 0.85,      # down to this fraction of our planned speed there.
    'opp_fr_tgap': 0.05,        # s, (B) time gap kept on top of opp_len + opp_gap behind a car in our lane.
    'opp_fr_q_rate': 0.0,       # m/s, (C) rate of the offset toward an overtake. <= 0 -> opp_q_rate.
    'opp_fr_pass_w': 0.0,       # m, (C) lateral centre distance to the overtaken car. <= 0 -> opp_pass_w.
    'opp_fr_give': 0.0,         # s, (C) overtake without getting closer for this long is given up. <= 0 -> never.
    'opp_fr_cool': 2.0,         # s, (C) no new overtake for this long after giving up.
    'opp_fr_back': 0.0,         # m/s, (C) rate of the offset on the way back to the line. <= 0 -> opp_q_rate.
    'opp_bnd_rate': 4.0,        # m/s, (D) highest rate of the bounds from cars alongside. <= 0 -> they jump.
    # -- Late offset (spec 0046, opp_step(), needs opp_free and the planned line). Until an overtake is due
    #    the offset of the line stays 0. An overtake starts when the time until we catch the car (pace ratio,
    #    spec 0045 A) is not longer than the sideways move takes at opp_sh_rate plus opp_sh_t, or the
    #    following limit holds us back, and only if the line leaves room to clear the car all along the
    #    way beside it (opp_sh_fit). The offset shrinks ahead of places where the planned line runs close to the
    #    edge (OppOffset), and the steering follows the direction and curvature of the shifted line. --
    'opp_sh': 1.0,              # > 0.5 -> on; <= 0.5 -> everything below off (spec 0045 as is).
    'opp_sh_t': 0.5,            # s, the sideways move is done this long before we would touch the car.
    'opp_sh_rate': 3.0,         # m/s, highest rate of the offset toward an overtake (instead of opp_q_rate),
    'opp_sh_back': 3.0,         # m/s, and on the way back to the line.
    'opp_sh_acc': 6.0,          # m/s^2, highest change of that rate (S-shaped moves).
    'opp_sh_lat': 5.0,          # m/s^2, extra lateral acceleration allowed where the offset shrinks ahead of an edge.
    'opp_sh_fit': 1.0,          # > 0.5 -> an overtake needs room to clear the car until we are past it.
    'opp_sh_trk': 1.0,          # > 0.5 -> steering with the slope / curvature of the shifted line.
    'opp_sh_ev': 0.0,          # s, the shifted line stays speed (m/s) * this farther from the edge than opp_edge.
    # -- Attack with a chance (spec 0047, opp_step(), needs opp_sh). An overtake starts (and goes on) only if a
    #    short simulation of both cars (opp_at_sim(): we on the shifted line, the car ahead at the speeds it
    #    showed at the same places of the track, else a model of the bots) says that we get past it within
    #    opp_at_t s; being held up behind it or closing in while it brakes earlier is no reason. A car that is
    #    standing or very slow is always driven around. --
    'opp_at': 1.0,              # > 0.5 -> on; 0 < x <= 0.5 -> only evaluated for --log; <= 0 -> off (spec 0046 as is).
    'opp_at_t': 6.0,            # s, horizon of the simulation.
    'opp_at_m': 2.0,            # m, room between the bumpers once past it that counts as a pass.
    'opp_at_keep': 6.0,         # m, an overtake in progress goes on while the pass fails by less than this.
    'opp_at_commit': 6.0,       # m, the car less than this ahead (centres): the overtake is not given up.
    'opp_at_slow': 0.5,         # a car below this fraction of our planned speed at its place (and not speeding up)
                                # is an obstacle: driven around by the rule of spec 0046.
    'opp_at_lead_a': 0.6,       # acceleration of the car ahead as a fraction of ours at the same speed (bots: ~0.5-0.6).
    'opp_at_rec': 1.0,          # > 0.5 -> use the speeds recorded from the cars ahead at the same places.
    'opp_at_need': 0.0,         # m, an overtake starts only if the simulated lead gets at least this beyond a pass.
    'opp_at_nomap': 0.0,        # > 0: before the track is known (no plan, no simulation) an overtake starts only on a
                                # car slower than this fraction of our speed. 0 = rule of spec 0041.
    'opp_at_lat': 1.0,          # > 0: the offset moves with at most this fraction of the lateral grip the planned
                                # curve leaves (in a corner at the limit: hardly any move), and the simulation
                                # knows that the move takes longer there. <= 0 -> opp_sh_acc everywhere.
    'opp_at_pred': 0.0,         # > 0: during an overtake the following limit takes our line where it will be when we
                                # reach the car (this fraction of the sideways move still possible until then).
    'opp_err_slow': 1.5,        # m, with a shifted line: the car this far outside of it in a corner slows down
    'opp_err_drop': 0.0,        # by this (km/h per m more) below its speed. <= 0 -> off (20 lost time in races).
    'opp_ex_t': 0.0,            # s, waiting behind a car: extra time gap from our braking point to the slowest point of
                                # the corner (run-up for the exit). 0 = off.
    'opp_xp': 0.0,              # exploration for data collection: probability per second of waiting that an overtake
                                # starts although the rule says wait (there must be room). 0 = off (races).
    'opp_xp_seed': 0,           # int, random seed of it (same seed -> same race).
    # -- First lap in a crowd (spec 0048, opp_step()). Each 0 = spec 0047 as is; only opp_at_dir is on. --
    'opp_at_dir': 1.0,          # > 0.5 -> the limit of opp_at_lat holds only for a move away from the planned line toward
                                # the inside of the curve; a move outward or back to the line uses opp_sh_acc.
    'opp_nm_cl': 0.0,           # m/s, > 0: before the track is known (no plan) an overtake starts only on a car we close
                                # in on at least this fast (being held up behind it is no reason)
    'opp_nm_d': 0.0,            # m, > 0: opp_nm_cl only within this distRaced from the start (0 = until the plan).
    'opp_nm_fr': 30.0,          # km/h, > 0: before the track is known, with our own target more than this above our speed,
                                # the following limit takes the car ahead as keeping its speed (spec 0053). 0 = off.
    'opp_in_w': 2.4,            # m, > 0: a car less than opp_len ahead whose centre is less than this beside ours limits
                                # the speed (instead of OPP_FR_N_IN), also before the track is known (spec 0053, was 0).
    'opp_in_l1': 0.0,           # > 0.5 -> opp_in_w only on the first lap (lastLapTime still 0).
    'opp_lap_pace': 0.0,        # > 0: a car whose mean speed is below this fraction of our planned speed (OPP_LAP_*)
                                # is driven around like a standing one (rule of spec 0046), not simulated.
    # -- Fewer contacts (spec 0054, opp_step()). opp_side_vt, opp_hit_t, opp_near_d, opp_slow_v, off_back 0 = spec 0053 as is. --
    'opp_side_vt': 0.55,        # s, moving toward a car alongside the line stops this * our lateral speed before the bound of
                                # opp_side_w (the car needs this time to stop its sideways move).
    'opp_hit_t': 0.4,           # s, > 0: a car ahead whose tail we reach within this counts as in our lane if we are then
    'opp_hit_w': 2.2,           # m, closer than this beside it (centres) going on with our lateral speed now,
                                # wherever the planned line goes.
    'opp_near_d': 10.0,         # m, > 0: a car ahead nearer than this counts as in our lane while it is less than opp_hit_w
                                # beside where we are now (turning in behind it the planned line leaves its lane for a
                                # moment: the limit vanished and we accelerated into it).
    'opp_slow_v': 20.0,         # m/s, > 0: a car slower than this (and than half our speed; spun, standing across the
    'opp_slow_w': 1.0,          # road) is passed this much (m) farther away.
    'off_back': 2.5,            # > 0: in a race, after a spin and farther than OFF_BACK_D0 m beyond the edge the car heads
                                # back this many times steeper (offtrack_pos_gain; full from OFF_BACK_D1 m) and without
                                # off_soft (planned speed beside the track): the ends of walls stand there.
    # -- Attack plan (spec 0055, opp_plan(), needs opp_at and the planned line). One decision before the corner instead of
    #    one per step: follow -> attack (one side, kept) -> beside -> past it, or back behind it until the corner is over.
    #    A simulation of both cars with their sideways positions decides. opp_plan 0 = spec 0054 as is. --
    'opp_plan': 0.0,            # > 0.5 -> on.
    'opp_pl_w': 3.0,            # m, lateral centre distance to the car we attack,
    'opp_pl_clear': 2.3,        # m, from this lateral distance on we may drive up beside it.
    'opp_pl_in': 1.4,           # attack on the inside of a corner: at the turn-in our nose must be at least this many car
                                # lengths past its tail (1 = level),
    'opp_pl_out': 1.6,          # on the outside our centre at least this many car lengths past its centre.
    'opp_pl_t': 0.6,            # s, the move starts when we reach the car within the time of the move + this.
    'opp_pl_ds': 60.0,          # m, cars farther ahead are not attacked.
    'opp_pl_ok': 3,             # int, simulations in a row that must see the pass before the attack starts,
    'opp_pl_no': 5,             # int, and in a row without it before it is given up (never beside the car).
    'opp_pl_side_t': 0.6,       # s, a car ahead counts as alongside (line kept away from it) only if we are beside it within
                                # this time (spec 0045: every car up to OPP_SIDE_T * speed ahead).
    'opp_pl_gap': 2.0,          # m, more room to the car we follow (while not attacking it) in and before corners.
    'opp_pl_pace': 0.80,        # > 0: the plan only when the nearest car ahead drives at least this fraction of our planned
                                # speed (measured, mean); a slower one is overtaken by the rule of spec 0054.
    'opp_pl_gate_t': 1.0,       # s, > 0: this long before the braking point an attack is checked: on the inside of the corner the
    'opp_pl_gate_in': -2.0,     # m, centre of the car may be at most this far ahead of ours (< 0: this far behind ours),
    'opp_pl_gate_out': -3.0,    # m, on the outside at most this; else we drop back behind it,
    'opp_pl_vback': 6.0,        # m/s, this much slower than it. opp_pl_gate_t <= 0 -> no check.
    # -- Off track after an overtake (spec 0047). Beside the edge, nearly parallel to the track and not sliding the
    #    car keeps following the planned line at off_k of its speed instead of braking to offtrack_speed. --
    'off_soft': 1.0,            # 1 = only with a shifted line / a rival near (window rival_hold), 2 = always (changes
                                # solo runs), <= 0 -> off.
    'off_dist': 4.0,            # m, car centre at most this far beyond the edge,
    'off_angle': 0.25,          # rad, |angle to the track| at most this,
    'off_beta': 8.0,            # deg, |body slip angle| at most this; else the old way (offtrack_speed).
    'off_k': 1.0,               # target speed = this * the planned speed (also for the corner ahead),
    'off_kd': 0.05,             # 1/m, less by this fraction per metre beyond the edge.
    'off_acc': 1.0,             # highest throttle there.
    # -- Errors of an overtake are not errors of the track (spec 0047): with the line shifted by more than
    #    rival_q, and for rival_hold steps after, events (edge, angle, slip) are not learned for the following
    #    laps (learn_*, map_learn_*). --
    'learn_rival': 1.0,         # > 0.5 -> on.
    'learn_rival_lap': 0.0,     # > 0.5 -> such an event still caps the rest of the current lap (as learn_contact_lap).
    'rival_q': 0.3,             # m
    'rival_dist': 12.0,         # m, a car nearer than this also opens the window of off_soft 1.
    'rival_hold': 100,          # steps
}
# Angles (deg) of the 19 'track' range finders; must match the init string in
# Client.setup_connection(). Negative = left of the car axis, positive = right.
TRACK_SENSOR_ANGLES= [-45, -19, -12, -7, -4, -2.5, -1.7, -1, -.5, 0,
                      .5, 1, 1.7, 2.5, 4, 7, 12, 19, 45]

# == Corner radius estimator (spec 0020, used only when corner_k > 0) ==
CORNER_R_MAX= 1000.0       # m, edge triples straighter than this count as straight (upper clamp of R).
CORNER_R_MIN= 5.0          # m, lower clamp of the estimated centre-line radius.
CORNER_MIN_CHORD= 1.0      # m, edge-point triples shorter than this are skipped (rounding noise).
CORNER_AGREE= 0.25         # two overlapping triples must agree within this relative difference.
SENSOR_NO_HIT= 199.0       # m, a ray this long did not reach an edge (sensor range 200 m).
TRACK_WIDTH_DEFAULT= 12.0  # m, track width assumed until it is measured on a straight.
TRACK_WIDTH_MIN= 4.0       # m, width measurements outside MIN..MAX are ignored.
TRACK_WIDTH_MAX= 30.0      # m
CORNER_WIDTH_R= 300.0      # m, edges straighter than this radius allow a width measurement.
TRACK_WIDTH_RATE= 0.1      # weight of a new width measurement in the running average.

# == Learning over laps (spec 0020, used only when learn_down > 0) ==
LEARN_LOOKAHEAD= 300.0     # m, caps farther ahead than this are ignored (> braking distance from 300 km/h).
LEARN_REFRACTORY_STEPS= 25 # int, steps (~0.5 s) after a recorded event before the next one counts.
LEARN_WRAP_MIN_DIST= 50.0  # m, distFromStart must have been above this for a drop to count as a new lap.

# == Lateral grip (spec 0023) ==
SLIP_MIN_SPEED= 30.0       # km/h, below this speedX the slip angle is not used (no slip control,
                           # no beta events) and the steer-lock slowdown does not act; also its floor.

# == Racing line (spec 0024, used only when line_out/line_in/line_exit != 0) ==
LINE_TURN_DEG= 10.0        # deg, with < 3 inner-edge points: longest ray this far off the track axis = in the corner.
LINE_EDGE_MARGIN= 0.1      # |target| stays this far inside edge_pos, so the wall guard does not fight the line.
LINE_STEP_S= 0.02          # s per step, to integrate the distance driven on the exit.

# == Track map and plan (spec 0026, used only when map_on > 0.5) ==
MAP_MIN_SPEED= 10.0        # km/h, no mapping below this speed (standing on the grid adds nothing).
MAP_MAX_ANGLE= 0.6         # rad, no mapping and no plan while |angle| is above this (spin, recovery).
MAP_SPAN_MAX= 25.0         # m, curvature samples over a longer centre-line interval are dropped (too blurred).
MAP_AHEAD_MAX= 60.0        # m, samples ending farther ahead than this are dropped.
MAP_KAPPA_MAX= 0.2         # 1/m, |curvature| above this (R < 5 m) is a bad sample.
MAP_MIN_COVER= 0.9         # fraction of bins with samples needed before a plan is made.
MAP_KAPPA_EPS= 1e-4        # 1/m, curvature floor in the corner speed (R = 10 km).
MAP_AT_LIMIT= 0.95         # speedX >= this * planned speed = driving at the limit (for map_learn_up).
MAP_BAD_RATIO= 0.9         # an event lowers the grip factor only if speedX >= this * planned speed
                           # (well below the plan the speed was not the cause).
MAP_F_MIN= 0.5             # lower / upper bound of the per-bin grip factor.
MAP_F_MAX= 2.0
MAP_W_POW= 6.0             # sample weight per bin = overlap / span^MAP_W_POW: the shortest (sharpest)
                           # samples of a bin dominate, long chords only fill bins nothing else covers.
MAP_LIVE_OFF= 1.0          # map_live_tol >= this -> no live cross-check.
MAP_LIVE_KMIN= 0.002       # 1/m, live samples gentler than this (R > 500 m) are not checked.
MAP_LIVE_SPAN_MIN= 5.0     # m, shorter live samples are not checked (a short kink of the edge
                           # is cut by the car's path; the map keeps it as a bin mean).
MAP_LINE_SMOOTH= 15.0      # m, moving-average window over the planned line.
MAP_APEX_FRAC= 0.9         # apex = middle of the corner bins with |kappa| >= this * the corner's max.

# == Planned line and path tracking (spec 0027, used only when map_on and path_on > 0.5) ==
PATH_NODE_M= 5.0           # m, spacing of the line nodes along the centre line (rounded to whole map bins).
PATH_SWEEPS= 16            # int, relaxation sweeps per level of the line (estimated lap time within
                           # 0.1 % of 50 sweeps; ~23 ms per plan on 3.6 km, ~41 ms on 6.3 km).
PATH_MIN_NODES= 8          # the coarsest level of the line keeps at least this many nodes.
PATH_WORK_STEP= 1000       # node updates of the line per driving step (~1 ms): the plan is spread over
                           # ~30-60 steps (0.6-1.2 s) so no step is late for the server (spec 0027 fix).
PATH_CHUNK= 300            # iterations of the other plan loops (bins / nodes) per driving step.
PATH_CLOSE_MAX= 0.5        # rad, mapped heading change over a lap farther than this from k*2*pi -> no line.
PATH_WHEELBASE= 2.95       # m, car1-ow1 wheelbase (front axle +1.6 m, rear axle -1.35 m from the CG).
PATH_REAR= 1.35            # m, CG -> rear axle: the reference point of the pure pursuit.
PATH_STEER_LOCK= math.radians(21.0)  # rad, car1-ow1 front wheel angle at steer = 1.
PATH_DRAG= 0.0003          # 1/m, aero drag / mass (Cx 0.32) in the forward pass: a_drag = this * v^2.
PATH_ELLIPSE_MIN= 0.1      # braking left at the lateral limit (fraction of b(v)) whatever path_ellipse.
PATH_MIN_SPEED= 10.0       # km/h, below this the reactive steering is used.

# == Path tracking v2 (spec 0029) ==
PATH_FB_V0= 5.0            # m/s added to the speed in the Stanley term (finite gain when slow).
PATH_IN_KMIN= 0.002        # 1/m, planned curvature below this (R > 500 m) has no inside / outside.
PATH_CHK_AHEAD= 400.0      # m, plan bins farther ahead than this are not checked (> braking from 300 km/h).
PATH_LD_MIN= 4.0           # m, shortest pure-pursuit look-ahead of path_ld_k (spec 0033).
PATH_UB_AREF= 10.0         # m/s^2, lateral acceleration of weight 1 in the path_ub_rate update (spec 0033).
PATH_UB_WMAX= 3.0          # cap of that weight.
PATH_UB_EMAX= 2.0          # m, lateral error is clipped to +-this in the update (slides do not dominate).

# == Track map database (spec 0030, used only when map_on and map_db > 0.5) ==
MAPDB_FILE= os.path.join(os.path.dirname(os.path.abspath(__file__)), 'maps', 'track_maps.json')
MAPDB_LEN_TOL= 3.0         # m, lap length at the start line (largest distFromStart) must be within this of
                           # the candidate's length; before the line distFromStart <= length + this.
MAPDB_SPAN_MIN= 5.0        # m, shorter curvature samples are not scored (heading of short chords is noise).
MAPDB_RES_CLIP= 0.1        # rad, |heading error| of one sample is clipped to this (a bad ray costs little).
MAPDB_MIN_N= 100           # int, samples needed before a candidate can be chosen or a window judged.
MAPDB_RATIO= 2.0           # the best candidate's RMS must be below the second best's / this.
MAPDB_TURN_MIN= 0.5        # rad, the best candidate must have turned this much (sum of |heading change|)
                           # from the start line to the car before it is taken: on straights every map fits.
MAPDB_TURN_GIVEUP= 2.0     # rad turned by the best candidate without a clear winner -> give up.
MAPDB_WIN= 200.0           # m of distRaced per window of the running fit check after recognition.
MAPDB_FAIL_K= 2.0          # window RMS > this * map_db_tol -> the database map does not fit: dropped.
MAPDB_NO_PLAN= ('dirt/',)  # recognised but no database plan: loose surface (friction 0.75-0.9 against
                           # 1.0-1.25 on road tracks), the plan's grip model is for asphalt.
MAPDB_LEN_MAX= 10000.0     # m, no database plan on longer tracks (spring 22 km: the spec 0026 part of
                           # the plan, map_plan(), takes ~25 ms in one step -> server timeouts).
MAPTUNE_FILE= os.path.join(os.path.dirname(os.path.abspath(__file__)), 'maps', 'track_tune.json')  # spec 0049
MAPTUNE= None              # corrections loaded by maptune_load() (dict name -> entry), {} = none.
MAPDB= None                # database loaded by mapdb_load() (dict name -> track), {} = none.

# == Vertical profile (spec 0032, used only when map_vert_a or map_vert_crest > 0) ==
MAP_VERT_AHEAD= 300.0      # m, vertical speed caps farther ahead than this are ignored (as LEARN_LOOKAHEAD).
MAP_VERT_KMIN= 2e-4        # 1/m, |vertical curvature| below this (R > 5 km) gets no cap.

# == Opponents (spec 0041, used only when opp_on > 0.5 and a car is within opp_range) ==
# 'opponents' (scr_server ObstacleSensors): sector i holds the distance (m, between car centres) of
# the nearest car at car-frame angles [-180 + 10 i, -170 + 10 i) deg, negative = left (as 'track');
# straight ahead is the border of sectors 17 and 18; 200 = no car.
OPP_SECTORS= 36
OPP_SECTOR_DEG= 10.0
OPP_RANGE_MAX= 200.0       # m, sensor limit (spec 0059).
OPP_DT= 0.02               # s per step.
OPP_MATCH_D= 3.0           # m, a car seen now is the one seen last step in a sector at most OPP_MATCH_DI away
OPP_MATCH_DI= 2            # whose distance differs by less than this (nearest such).
OPP_LAT_DRIFT= 1.0         # m/s, lateral speed allowed to a tracked car when its lateral interval is carried over
OPP_LAT_DRIFT_C= 4.0       # (the interval is then intersected with the new one); OPP_LAT_DRIFT_C where the mapped
OPP_DRIFT_R= 300.0         # centre line under the car is tighter than OPP_DRIFT_R m (or without a map).
OPP_HOLD= 25               # int, steps an overtake keeps its target while no side is free (interval flicker).
OPP_SIDE_LOCK= 0.5         # m, once the line offset is this far toward the side of an overtake, the side is kept.
OPP_OFF= 1.0               # m, lateral intervals are cut to the track +- this (cars farther out do not matter).
OPP_PROJ_IT= 3             # int, iterations projecting a point onto the mapped centre line.
OPP_JOIN= 20.0             # m, our path goes from the car's position to the commanded line over ~this (e^-1).
OPP_SIDE_SEP= 0.5          # m, a car alongside must be this far left / right of us to count for one side.
OPP_SIDE_T= 0.3            # s, cars up to opp_side_len + speed * this ahead also count as alongside (no moving
                           # the line toward a car just ahead, e.g. back onto the racing line after an overtake).
OPP_PUSH= 1.0              # m, a car alongside never asks for more than this lateral move away at once.
OPP_SIDE_HYST= 2.0         # m, the side of an overtake in progress is kept unless the other side is this much shorter.
OPP_PASS_AHEAD= 20.0       # m beyond the overtaken car in which other cars block a side.
OPP_INF= 1e9
# Offset line speed (spec 0043, used only when opp_ql > 0.5, a planned line exists and the offset or its target != 0)
OPP_QL_KREL= 0.02          # the shifted line counts as tighter where |its curvature| > |planned| * (1 + this).
OPP_QL_VMIN= 5.0           # m/s, speed floor in the offset prediction and the time estimate.
OPP_QL_RB_MIN= 0.5         # the car ahead is taken at least this fraction of our speeds in the estimate.
OPP_QL_CHORD= 20.0         # m, curvature of the shifted and planned line from the nodes this far before / after.
OPP_QL_SIDE_T= 1.0         # s, the bounds from cars alongside count for the shifted line up to speed * this ahead.

# Free pace in traffic (spec 0045, used only when opp_free > 0.5, a planned line exists and a car is tracked)
OPP_FR_STEP= 10.0          # m, step of the speed profile ahead.
OPP_FR_N= 31               # int, points of the profile (300 m: braking distance from 300 km/h + a second).
OPP_FR_AMAX= 13.0          # m/s^2, our acceleration: min(this, OPP_FR_POW / v) - OPP_FR_DRAG*v^2
OPP_FR_POW= 610.0          # (fit of car1-ow1 at full throttle in solo logs: 12 m/s^2 at 40 m/s, 7 at 60, 2.5 at 80).
OPP_FR_DRAG= 0.00085
OPP_FR_DT= 0.2             # s, time step and
OPP_FR_NT= 15              # int, number of steps of the expected motion of the car ahead (3 s).
OPP_FR_LEAD_BMAX= 25.0     # m/s^2, the car ahead never brakes harder than this in it.
OPP_FR_RHO= 0.05           # weight of a new sample in the pace ratio rho (per step, time constant ~0.4 s).
OPP_FR_EPS= 0.01           # pace ratio above 1 - this: never caught.
OPP_FR_KEEP= 2.0           # an overtake in progress goes on while tc < this * opp_fr_tc.
OPP_FR_DS_IN= 3.0          # m, a car less than opp_len but more than this ahead and
OPP_FR_N_IN= 1.8           # m, less than this beside us (centres) is touched by our nose: go
OPP_FR_V_IN= 3.0           # m/s, this much slower than it.
OPP_FR_LD= 30.0            # m, a new bound from a car alongside starts outside the line up to this far ahead.

OFF_BACK_D0, OFF_BACK_D1= 1.0, 3.0      # m, spec 0054 (off_back).
OFF_BACK_V= 60.0           # km/h, faster than this along the track = driving again after a spin (off_back).
OPP_NM_PROF= {'c': [OPP_INF]*OPP_FR_N}   # spec 0053: no expected braking of the car ahead (opp_nm_fr).

# Late offset (spec 0046, used only when opp_free and opp_sh > 0.5 and a planned line exists)
OPP_SH_BACK= 40.0          # m, the offset profile also covers this far behind the car (chords, slopes).
OPP_SH_CHORD= 15.0         # m, finite differences of the shift (slope, curvature) in the steering.
OPP_SH_TC= 10.0            # s, a car we catch later than this is never a reason to look for a side.
OPP_SH_LOST= 25            # int, steps the car must be out of reach before an overtake in progress is given up.
OPP_SH_KEEP= 2.0           # out of reach = time to catch > this * the time needed for the move.
OPP_SH_PASS_MAX= 150.0     # m, longest way alongside checked for room.

# Attack with a chance (spec 0047, used only when opp_sh > 0.5 and opp_at > 0)
OPP_AT_EVERY= 4            # int, steps between two simulations (the results in between are kept).
OPP_AT_DT= 0.1             # s, time step of the simulation.
OPP_AT_LOOK= 400.0         # m, way ahead covered by it.
OPP_AT_K= ((20.0, 1.0), (28.0, 1.0), (35.0, 0.92), (48.0, 0.78), (62.0, 0.70), (95.0, 0.70))
                           # speed of a bot in a corner / our planned speed there, by planned speed (m/s): median
                           # over 132 races (bots are as fast as our plan in slow corners, much slower in fast ones).
OPP_AT_B= 13.0             # m/s^2, braking of the car ahead before corners without a record (median).
OPP_AT_AGE= 10             # int, steps a car must have been tracked before its speed is recorded / used.
OPP_AT_REC_D= 80.0         # m, cars farther ahead are not recorded (closing speed too noisy).
OPP_AT_LOST= 15            # int, steps without a chance before an overtake in progress is given up.
OPP_AT_XP_MIN= 100         # int, steps an exploration attack is kept at least.
OPP_AT_XP_DS= 40.0         # m, exploration attacks start on a car nearer than this.
OPP_AT_ACC_MIN= 1.0        # m/s^2, the offset can always move with this lateral acceleration.
OPP_PL_KA0= 0.8            # spec 0055 (opp_pl_model()): acceleration of a car ahead / ours before anything was seen,
OPP_PL_LEARN= 0.02         # weight of a new sample (per step),
OPP_PL_AGE= 25             # int, steps a car must have been tracked for a sample,
OPP_PL_REC_D= 50.0         # m, and at most this far ahead,
OPP_PL_VMIN= 15.0          # m/s, and at least this fast.
OPP_PL_ACC= 2.0            # m/s^2, speeding up = more than this.
OPP_PL_KMIN= 1 / 250.0     # 1/m, planned curvature of a corner (opp_pl_turn()).
OPP_PL_FADE= 60.0          # m, a car ahead comes to the planned line over this distance (e^-1).
OPP_PL_LAG= 0.3            # s, before our sideways move shows.
OPP_PL_BACK_T= 2.5         # s, dropping back behind a car takes at most this long.
OPP_PL_NOSE= 0.5           # m, bumper gap kept behind it in the simulation.
OPP_PL_QHYS= 0.6           # m, the target of an attack follows the car only in steps larger than this.
OPP_PL_COOL= 1.5           # s, no new attack for at least this long after giving up,
OPP_PL_CORNER= 150.0       # m, or until the apex if it is nearer than this.
OPP_AT_SLOW_A= 2.0         # m/s^2, a slow car speeding up by more than this is no standing obstacle.

# First lap in a crowd (spec 0048)
PL0= {'s': 0, 'sd': 0, 'n': 0, 'cool': 0.0, 'k': 0, 'qt': 0.0, 'why': None, 'old': False, 'gate': False}  # spec 0055: first state of opp_plan().
OPP_PL_PACE_W= 0.01        # weight of a new sample in the mean pace of a car (opp_pl_pace, per step).
OPP_LAP_W= 0.02            # weight of a new sample in a car's mean pace (speed / our planned speed there; ~1 s),
OPP_LAP_AGE= 50            # int, steps it must have been tracked before the mean counts (opp_lap_pace).

# == Opponent net (spec 0042, used only when opp_on and opp_nn > 0.5 and a car is tracked) ==
# MLP: OPP_NN_IN features (opp_step() part 6) -> OPP_NN_HID tanh units -> OPP_NN_OUT linear outputs.
# Weights in params opp_nn_w000 ...: for each hidden unit OPP_NN_IN input weights + bias, then for
# each output OPP_NN_HID weights + bias. Outputs, each through tanh (all 0 -> spec 0041 unchanged):
#   0: target line offset q_t += OPP_NN_DQ * tanh (m, > 0 = left),
#   1: following limit v = vo + k*(v - vo), k = exp(OPP_NN_VK * tanh) (vo = the lead car's speed, so
#      a car right behind is never passed faster than it goes, whatever k),
#   2: if tanh < 0: target speed capped at the reactive target * exp(OPP_NN_VS * tanh).
OPP_NN_IN= 16
OPP_NN_HID= 6
OPP_NN_OUT= 3
OPP_NN_NW= OPP_NN_HID*(OPP_NN_IN + 1) + OPP_NN_OUT*(OPP_NN_HID + 1)   # 123 weights
OPP_NN_KEYS= ['opp_nn_w%03d' % i for i in range(OPP_NN_NW)]
OPP_NN_DQ= 4.0             # m, largest correction of the target line offset.
OPP_NN_VK= 0.5             # log of the largest factor (and of 1 / the smallest) on the following margin.
OPP_NN_VS= 0.5             # log of 1 / the smallest factor of the speed cap (exp(-0.5) = 0.61).
OPP_NN_DS= 50.0            # m, distance scale of the lead car feature (exp(-ds / this)).
OPP_NN_SLOW= 100.0         # m, distance scale of the slow corner feature.
OPP_NN_K= 50.0             # m, curvature scale: feature tanh(this * kappa) (R 50 m -> 0.76).
OPP_NN_AHEAD= 50.0         # m, second curvature feature this far ahead.
DEFAULT_PARAMS.update((k, 0.0) for k in OPP_NN_KEYS)   # all 0 = no correction

# Build without track data (spec 0057, tools/build_single_file.py --no-track-data).
DEFAULT_PARAMS.update({"map_db": 0, "own_grip": 0.9, "own_vert": 1, "own_vert_a": 15, "tcs_slip": 0.12})

# == Echo re-sync (spec 0046, used only when echo_resync > 0.5) ==
ECHO_LOOK= 6               # steps after a commanded shift in which the new gear may still show up late
                           # (later or not at all: the shift says nothing about the delay).
ECHO_QUIET= 10             # a shift counts only if the commanded gear did not change for this many steps before.
ECHO_FAILS= 3             # after this many re-syncs in a row without a shift on time in between no more
                           # until one is (the gearbox itself is slow, not the answers).

# == Test conditions for robustness evaluation (spec 0038) ==
# Off unless this environment variable holds a JSON object (fitness.py --perturb sets it for the
# driver process); the race driver never sets it. Keys and neutral values: PERTURB_KEYS.
PERTURB_ENV= 'SNAKEOIL_PERTURB'
PERTURB_KEYS= {
    'seed': 0,          # int, random seed (the run stays deterministic for a given seed).
    'delay': 0,         # int steps, extra delay of the sent action from step delay_from on (the client
                        # one step behind after a server timeout: the late answer waits in the UDP queue).
    'delay_from': 0,    # int, step (0 = first sensor packet = first --log row) where the delay starts;
                        # at that step the server repeats the previous action (as after a timeout).
    'lag_p': 0.0,       # probability per step of a server timeout: the previous action is repeated and
                        # the delay grows by one step, up to lag_max (random timeouts).
    'lag_max': 1,       # int steps, largest delay from lag_p events.
    'noise_angle': 0.0, # rad, std of the gaussian noise on 'angle'.
    'noise_tpos': 0.0,  # std of the gaussian noise on 'trackPos' (1 = half the track width).
    'noise_speed': 0.0, # km/h, std of the gaussian noise on speedX and speedY.
    'noise_track': 0.0, # relative std of the range finders (SCR noisy mode: 0.1), rays < 0 untouched.
    'steer_scale': 1.0, # sent steer = clip(steer*steer_scale, -1, 1) (steering gain different from the model).
    'hold_p': 0.0,      # probability per step that the server keeps the previous action for hold_n steps
                        # (a client hiccup with client_resync: answers dropped, no lasting delay).
    'hold_n': 8,        # int steps of such a hold.
    'stall_p': 0.0,     # probability per step that the client stalls stall_s before answering: real
                        # server timeouts (the server waits ~10 ms on PERUN, a 0.15 s stall = 14-15 of them).
    'stall_at': -1,     # int, step with one such stall (-1 = none).
    'stall_s': 0.15,    # s, length of a stall.
}

def load_params(path):
    '''Load a JSON object from `path` and return DEFAULT_PARAMS overridden by
    it. Raises ValueError on unreadable file, unknown keys or non-numbers.'''
    try:
        with open(path, encoding='utf-8') as f:
            data= json.load(f)
    except (OSError, ValueError) as why:
        raise ValueError('cannot read params file %s: %s' % (path, why))
    if not isinstance(data, dict):
        raise ValueError('params file %s must contain a JSON object' % path)
    unknown= sorted(set(data) - set(DEFAULT_PARAMS))
    if unknown:
        raise ValueError('unknown parameter(s) in %s: %s\nknown: %s' % (
            path, ', '.join(unknown), ', '.join(sorted(DEFAULT_PARAMS))))
    P= dict(DEFAULT_PARAMS)
    for k, v in data.items():
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            raise ValueError('parameter %s in %s must be a number, got %r' % (k, path, v))
        P[k]= v
    return P

# Initialize help messages
ophelp=  'Options:\n'
ophelp+= ' --host, -H <host>    TORCS server host. [localhost]\n'
ophelp+= ' --port, -p <port>    TORCS port. [3001]\n'
ophelp+= ' --id, -i <id>        ID for server. [SCR]\n'
ophelp+= ' --steps, -m <#>      Maximum simulation steps. 1 sec ~ 50 steps. [100000]\n'
ophelp+= ' --episodes, -e <#>   Maximum learning episodes. [1]\n'
ophelp+= ' --track, -t <track>  Your name for this track. Used for learning. [unknown]\n'
ophelp+= ' --stage, -s <#>      0=warm up, 1=qualifying, 2=race, 3=unknown. [3]\n'
ophelp+= ' --debug, -d          Output full telemetry.\n'
ophelp+= ' --log, -l <file.csv> Write per-step telemetry CSV and print a run summary.\n'
ophelp+= ' --params, -P <file.json> Override driver parameters (see params/default.json).\n'
ophelp+= ' --help, -h           Show this help.\n'
ophelp+= ' --version, -v        Show current version.'
usage= 'Usage: %s [ophelp [optargs]] \n' % sys.argv[0]
usage= usage + ophelp
version= "20130505-2"

def clip(v,lo,hi):
    if v<lo: return lo
    elif v>hi: return hi
    else: return v

def bargraph(x,mn,mx,w,c='X'):
    '''Draws a simple asciiart bar graph. Very handy for
    visualizing what's going on with the data.
    x= Value from sensor, mn= minimum plottable value,
    mx= maximum plottable value, w= width of plot in chars,
    c= the character to plot with.'''
    if not w: return '' # No width!
    if x<mn: x= mn      # Clip to bounds.
    if x>mx: x= mx      # Clip to bounds.
    tx= mx-mn # Total real units possible to show on graph.
    if tx<=0: return 'backwards' # Stupid bounds.
    upw= tx/float(w) # X Units per output char width.
    if upw<=0: return 'what?' # Don't let this happen.
    negpu, pospu, negnonpu, posnonpu= 0,0,0,0
    if mn < 0: # Then there is a negative part to graph.
        if x < 0: # And the plot is on the negative side.
            negpu= -x + min(0,mx)
            negnonpu= -mn + x
        else: # Plot is on pos. Neg side is empty.
            negnonpu= -mn + min(0,mx) # But still show some empty neg.
    if mx > 0: # There is a positive part to the graph
        if x > 0: # And the plot is on the positive side.
            pospu= x - max(0,mn)
            posnonpu= mx - x
        else: # Plot is on neg. Pos side is empty.
            posnonpu= mx - max(0,mn) # But still show some empty pos.
    nnc= int(negnonpu/upw)*'-'
    npc= int(negpu/upw)*c
    ppc= int(pospu/upw)*c
    pnc= int(posnonpu/upw)*'_'
    return '[%s]' % (nnc+npc+ppc+pnc)

class Client():
    def __init__(self,H=None,p=None,i=None,e=None,t=None,s=None,d=None,vision=False):
        # If you don't like the option defaults,  change them here.
        self.vision = vision

        self.host= 'localhost'
        self.port= 3001
        self.sid= 'SCR'
        self.maxEpisodes=1 # "Maximum number of learning episodes to perform"
        self.trackname= 'unknown'
        self.stage= 3 # 0=Warm-up, 1=Qualifying 2=Race, 3=unknown <Default=3>
        self.debug= False
        self.maxSteps= 100000  # 50steps/second
        self.logFile= None # Telemetry CSV path (--log); None = no logging.
        self.paramsFile= None # Driver params JSON (--params); None = DEFAULT_PARAMS.
        self.params= dict(DEFAULT_PARAMS) # Effective driver params used by drive_example().
        self.parse_the_command_line()
        if H: self.host= H
        if p: self.port= p
        if i: self.sid= i
        if e: self.maxEpisodes= e
        if t: self.trackname= t
        if s: self.stage= s
        if d: self.debug= d
        self.S= ServerState()
        self.R= DriverAction()
        self.setup_connection()

    def setup_connection(self):
        # == Set Up UDP Socket ==
        try:
            self.so= socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        except socket.error as emsg:
            print('Error: Could not create socket...')
            sys.exit(-1)
        # == Initialize Connection To Server ==
        self.so.settimeout(1)

        n_fail = 5
        while True:
            # This string establishes track sensor angles! You can customize them.
            #a= "-90 -75 -60 -45 -30 -20 -15 -10 -5 0 5 10 15 20 30 45 60 75 90"
            # xed- Going to try something a bit more aggressive...
            a= "-45 -19 -12 -7 -4 -2.5 -1.7 -1 -.5 0 .5 1 1.7 2.5 4 7 12 19 45"

            initmsg='%s(init %s)' % (self.sid,a)

            try:
                self.so.sendto(initmsg.encode(), (self.host, self.port))
            except socket.error as emsg:
                sys.exit(-1)
            sockdata= str()
            try:
                sockdata,addr= self.so.recvfrom(data_size)
                sockdata = sockdata.decode('utf-8')
            except socket.error as emsg:
                print("Waiting for server on %d............" % self.port)
                print("Count Down : " + str(n_fail))
                if n_fail < 0:
                    print("relaunch torcs")
                    os.system('pkill torcs')
                    time.sleep(1.0)
                    if self.vision is False:
                        os.system('torcs -nofuel -nodamage -nolaptime &')
                    else:
                        os.system('torcs -nofuel -nodamage -nolaptime -vision &')

                    time.sleep(1.0)
                    os.system('sh autostart.sh')
                    n_fail = 5
                n_fail -= 1

            identify = '***identified***'
            if identify in sockdata:
                print("Client connected on %d.............." % self.port)
                break

    def parse_the_command_line(self):
        try:
            (opts, args) = getopt.getopt(sys.argv[1:], 'H:p:i:m:e:t:s:l:P:dhv',
                       ['host=','port=','id=','steps=',
                        'episodes=','track=','stage=','log=','params=',
                        'debug','help','version'])
        except getopt.error as why:
            print('getopt error: %s\n%s' % (why, usage))
            sys.exit(-1)
        try:
            for opt in opts:
                if opt[0] == '-h' or opt[0] == '--help':
                    print(usage)
                    sys.exit(0)
                if opt[0] == '-d' or opt[0] == '--debug':
                    self.debug= True
                if opt[0] == '-H' or opt[0] == '--host':
                    self.host= opt[1]
                if opt[0] == '-i' or opt[0] == '--id':
                    self.sid= opt[1]
                if opt[0] == '-t' or opt[0] == '--track':
                    self.trackname= opt[1]
                if opt[0] == '-s' or opt[0] == '--stage':
                    self.stage= int(opt[1])
                if opt[0] == '-p' or opt[0] == '--port':
                    self.port= int(opt[1])
                if opt[0] == '-e' or opt[0] == '--episodes':
                    self.maxEpisodes= int(opt[1])
                if opt[0] == '-m' or opt[0] == '--steps':
                    self.maxSteps= int(opt[1])
                if opt[0] == '-l' or opt[0] == '--log':
                    self.logFile= opt[1]
                if opt[0] == '-P' or opt[0] == '--params':
                    self.paramsFile= opt[1]
                    try:
                        self.params= load_params(opt[1])
                    except ValueError as why:
                        print('Error: %s' % why)
                        sys.exit(-1)
                if opt[0] == '-v' or opt[0] == '--version':
                    print('%s %s' % (sys.argv[0], version))
                    sys.exit(0)
        except ValueError as why:
            print('Bad parameter \'%s\' for option %s: %s\n%s' % (
                                       opt[1], opt[0], why, usage))
            sys.exit(-1)
        if len(args) > 0:
            print('Superflous input? %s\n%s' % (', '.join(args), usage))
            sys.exit(-1)

    def get_servers_input(self):
        '''Server's input is stored in a ServerState object'''
        if not self.so: return
        sockdata= str()

        while True:
            try:
                # Receive server data
                sockdata,addr= self.so.recvfrom(data_size)
                sockdata = sockdata.decode('utf-8')
            except socket.error as emsg:
                print('.', end=' ')
                #print "Waiting for data on %d.............." % self.port
            if '***identified***' in sockdata:
                print("Client connected on %d.............." % self.port)
                continue
            elif '***shutdown***' in sockdata:
                if 'racePos' in self.S.d:
                    print((("Server has stopped the race on %d. "+
                            "You were in %d place.") %
                            (self.port,self.S.d['racePos'])))
                else:   # spec 0045: stopped before the first state packet
                    print("Server has stopped the race on %d before the start." % self.port)
                self.shutdown()
                return
            elif '***restart***' in sockdata:
                # What do I do here?
                print("Server has restarted the race on %d." % self.port)
                # I haven't actually caught the server doing this.
                self.shutdown()
                return
            elif not sockdata: # Empty?
                continue       # Try again.
            else:
                self.S.parse_server_str(sockdata)
                if self.debug:
                    sys.stderr.write("\x1b[2J\x1b[H") # Clear for steady output.
                    print(self.S)
                break # Can now return from this function.

    def respond_to_server(self):
        if not self.so: return
        try:
            message = repr(self.R)
            self.so.sendto(message.encode(), (self.host, self.port))
        except socket.error as emsg:
            print("Error sending to server: %s Message %s" % (emsg[1],str(emsg[0])))
            sys.exit(-1)
        if self.debug: print(self.R.fancyout())
        # Or use this for plain output:
        #if self.debug: print self.R

    def shutdown(self):
        if not self.so: return
        print(("Race terminated or %d steps elapsed. Shutting down %d."
               % (self.maxSteps,self.port)))
        self.so.close()
        self.so = None
        #sys.exit() # No need for this really.

class ServerState():
    '''What the server is reporting right now.'''
    def __init__(self):
        self.servstr= str()
        self.d= dict()

    def parse_server_str(self, server_string):
        '''Parse the server string.'''
        self.servstr= server_string.strip()[:-1]
        sslisted= self.servstr.strip().lstrip('(').rstrip(')').split(')(')
        for i in sslisted:
            w= i.split(' ')
            v= destringify(w[1:])
            if v != v or type(v) is list and any(x != x for x in v):
                # Spec 0053: the simulator can send NaN (seen in races); keep the last good value.
                old= self.d.get(w[0], 0.0 if type(v) is not list else [0.0]*len(v))
                v= [y if x != x else x for x, y in zip(v, old)] if type(v) is list and type(old) is list else old
            self.d[w[0]]= v

    def __repr__(self):
        # Comment the next line for raw output:
        return self.fancyout()
        # -------------------------------------
        out= str()
        for k in sorted(self.d):
            strout= str(self.d[k])
            if type(self.d[k]) is list:
                strlist= [str(i) for i in self.d[k]]
                strout= ', '.join(strlist)
            out+= "%s: %s\n" % (k,strout)
        return out

    def fancyout(self):
        '''Specialty output for useful ServerState monitoring.'''
        out= str()
        sensors= [ # Select the ones you want in the order you want them.
        #'curLapTime',
        #'lastLapTime',
        'stucktimer',
        #'damage',
        #'focus',
        'fuel',
        #'gear',
        'distRaced',
        'distFromStart',
        #'racePos',
        'opponents',
        'wheelSpinVel',
        'z',
        'speedZ',
        'speedY',
        'speedX',
        'targetSpeed',
        'rpm',
        'skid',
        'slip',
        'track',
        'trackPos',
        'angle',
        ]

        #for k in sorted(self.d): # Use this to get all sensors.
        for k in sensors:
            if type(self.d.get(k)) is list: # Handle list type data.
                if k == 'track': # Nice display for track sensors.
                    strout= str()
                 #  for tsensor in self.d['track']:
                 #      if   tsensor >180: oc= '|'
                 #      elif tsensor > 80: oc= ';'
                 #      elif tsensor > 60: oc= ','
                 #      elif tsensor > 39: oc= '.'
                 #      #elif tsensor > 13: oc= chr(int(tsensor)+65-13)
                 #      elif tsensor > 13: oc= chr(int(tsensor)+97-13)
                 #      elif tsensor >  3: oc= chr(int(tsensor)+48-3)
                 #      else: oc= '_'
                 #      strout+= oc
                 #  strout= ' -> '+strout[:9] +' ' + strout[9] + ' ' + strout[10:]+' <-'
                    raw_tsens= ['%.1f'%x for x in self.d['track']]
                    strout+= ' '.join(raw_tsens[:9])+'_'+raw_tsens[9]+'_'+' '.join(raw_tsens[10:])
                elif k == 'opponents': # Nice display for opponent sensors.
                    strout= str()
                    for osensor in self.d['opponents']:
                        if   osensor >190: oc= '_'
                        elif osensor > 90: oc= '.'
                        elif osensor > 39: oc= chr(int(osensor/2)+97-19)
                        elif osensor > 13: oc= chr(int(osensor)+65-13)
                        elif osensor >  3: oc= chr(int(osensor)+48-3)
                        else: oc= '?'
                        strout+= oc
                    strout= ' -> '+strout[:18] + ' ' + strout[18:]+' <-'
                else:
                    strlist= [str(i) for i in self.d[k]]
                    strout= ', '.join(strlist)
            else: # Not a list type of value.
                if k == 'gear': # This is redundant now since it's part of RPM.
                    gs= '_._._._._._._._._'
                    p= int(self.d['gear']) * 2 + 2  # Position
                    l= '%d'%self.d['gear'] # Label
                    if l=='-1': l= 'R'
                    if l=='0':  l= 'N'
                    strout= gs[:p]+ '(%s)'%l + gs[p+3:]
                elif k == 'damage':
                    strout= '%6.0f %s' % (self.d[k], bargraph(self.d[k],0,10000,50,'~'))
                elif k == 'fuel':
                    strout= '%6.0f %s' % (self.d[k], bargraph(self.d[k],0,100,50,'f'))
                elif k == 'speedX':
                    cx= 'X'
                    if self.d[k]<0: cx= 'R'
                    strout= '%6.1f %s' % (self.d[k], bargraph(self.d[k],-30,300,50,cx))
                elif k == 'speedY': # This gets reversed for display to make sense.
                    strout= '%6.1f %s' % (self.d[k], bargraph(self.d[k]*-1,-25,25,50,'Y'))
                elif k == 'speedZ':
                    strout= '%6.1f %s' % (self.d[k], bargraph(self.d[k],-13,13,50,'Z'))
                elif k == 'z':
                    strout= '%6.3f %s' % (self.d[k], bargraph(self.d[k],.3,.5,50,'z'))
                elif k == 'trackPos': # This gets reversed for display to make sense.
                    cx='<'
                    if self.d[k]<0: cx= '>'
                    strout= '%6.3f %s' % (self.d[k], bargraph(self.d[k]*-1,-1,1,50,cx))
                elif k == 'stucktimer':
                    if self.d[k]:
                        strout= '%3d %s' % (self.d[k], bargraph(self.d[k],0,300,50,"'"))
                    else: strout= 'Not stuck!'
                elif k == 'rpm':
                    g= self.d['gear']
                    if g < 0:
                        g= 'R'
                    else:
                        g= '%1d'% g
                    strout= bargraph(self.d[k],0,10000,50,g)
                elif k == 'angle':
                    asyms= [
                          "  !  ", ".|'  ", "./'  ", "_.-  ", ".--  ", "..-  ",
                          "---  ", ".__  ", "-._  ", "'-.  ", "'\.  ", "'|.  ",
                          "  |  ", "  .|'", "  ./'", "  .-'", "  _.-", "  __.",
                          "  ---", "  --.", "  -._", "  -..", "  '\.", "  '|."  ]
                    rad= self.d[k]
                    deg= int(rad*180/PI)
                    symno= int(.5+ (rad+PI) / (PI/12) )
                    symno= symno % (len(asyms)-1)
                    strout= '%5.2f %3d (%s)' % (rad,deg,asyms[symno])
                elif k == 'skid': # A sensible interpretation of wheel spin.
                    frontwheelradpersec= self.d['wheelSpinVel'][0]
                    skid= 0
                    if frontwheelradpersec:
                        skid= .5555555555*self.d['speedX']/frontwheelradpersec - .66124
                    strout= bargraph(skid,-.05,.4,50,'*')
                elif k == 'slip': # A sensible interpretation of wheel spin.
                    frontwheelradpersec= self.d['wheelSpinVel'][0]
                    slip= 0
                    if frontwheelradpersec:
                        slip= ((self.d['wheelSpinVel'][2]+self.d['wheelSpinVel'][3]) -
                              (self.d['wheelSpinVel'][0]+self.d['wheelSpinVel'][1]))
                    strout= bargraph(slip,-5,150,50,'@')
                else:
                    strout= str(self.d[k])
            out+= "%s: %s\n" % (k,strout)
        return out

class DriverAction():
    '''What the driver is intending to do (i.e. send to the server).
    Composes something like this for the server:
    (accel 1)(brake 0)(gear 1)(steer 0)(clutch 0)(focus 0)(meta 0) or
    (accel 1)(brake 0)(gear 1)(steer 0)(clutch 0)(focus -90 -45 0 45 90)(meta 0)'''
    def __init__(self):
       self.actionstr= str()
       # "d" is for data dictionary.
       self.d= { 'accel':0.2,
                   'brake':0,
                  'clutch':0,
                    'gear':1,
                   'steer':0,
                   'focus':[-90,-45,0,45,90],
                    'meta':0
                    }

    def clip_to_limits(self):
        """There pretty much is never a reason to send the server
        something like (steer 9483.323). This comes up all the time
        and it's probably just more sensible to always clip it than to
        worry about when to. The "clip" command is still a snakeoil
        utility function, but it should be used only for non standard
        things or non obvious limits (limit the steering to the left,
        for example). For normal limits, simply don't worry about it."""
        self.d['steer']= clip(self.d['steer'], -1, 1)
        self.d['brake']= clip(self.d['brake'], 0, 1)
        self.d['accel']= clip(self.d['accel'], 0, 1)
        self.d['clutch']= clip(self.d['clutch'], 0, 1)
        if self.d['gear'] not in [-1, 0, 1, 2, 3, 4, 5, 6]:
            self.d['gear']= 0
        if self.d['meta'] not in [0,1]:
            self.d['meta']= 0
        if type(self.d['focus']) is not list or min(self.d['focus'])<-180 or max(self.d['focus'])>180:
            self.d['focus']= 0

    def __repr__(self):
        self.clip_to_limits()
        out= str()
        for k in self.d:
            out+= '('+k+' '
            v= self.d[k]
            if not type(v) is list:
                out+= '%.3f' % v
            else:
                out+= ' '.join([str(x) for x in v])
            out+= ')'
        return out
        return out+'\n'

    def fancyout(self):
        '''Specialty output for useful monitoring of bot's effectors.'''
        out= str()
        od= self.d.copy()
        od.pop('gear','') # Not interesting.
        od.pop('meta','') # Not interesting.
        od.pop('focus','') # Not interesting. Yet.
        for k in sorted(od):
            if k == 'clutch' or k == 'brake' or k == 'accel':
                strout=''
                strout= '%6.3f %s' % (od[k], bargraph(od[k],0,1,50,k[0].upper()))
            elif k == 'steer': # Reverse the graph to make sense.
                strout= '%6.3f %s' % (od[k], bargraph(od[k]*-1,-1,1,50,'S'))
            else:
                strout= str(od[k])
            out+= "%s: %s\n" % (k,strout)
        return out

# == Misc Utility Functions
def destringify(s):
    '''makes a string into a value or a list of strings into a list of
    values (if possible)'''
    if not s: return s
    if type(s) is str:
        try:
            return float(s)
        except ValueError:
            print("Could not find a value in %s" % s)
            return s
    elif type(s) is list:
        if len(s) < 2:
            return destringify(s[0])
        else:
            return [destringify(i) for i in s]

class TelemetryLogger():
    '''Writes one CSV row per simulation step and collects a short run
    summary (max speed, first off-track, first damage, laps). Used only
    when the client is started with --log; the protocol part is untouched.'''
    columns= ['step', 'curLapTime', 'lastLapTime', 'distFromStart',
              'distRaced', 'speedX', 'speedY', 'trackPos', 'angle',
              'track_ahead', 'track_min', 'rpm', 'gear', 'damage',
              'steer', 'accel', 'brake', 'gear_cmd',
              'z', 'speedZ'  # spec 0019: appended at the end, old readers unaffected.
              ] + ['track_%d' % i for i in range(len(TRACK_SENSOR_ANGLES))]  # spec 0026: raw range finders.
    # Spec 0027: path tracking diagnostics, empty unless the driver follows a planned line
    # (path_active 0 = a line exists but the reactive steering is used this step).
    PATH_COLUMNS= ['path_active', 'path_line_pos', 'path_err', 'path_head_err', 'path_ld',
                   'path_v_plan', 'path_kappa',
                   'path_v_target']  # spec 0029: final target speed (km/h)
    columns= columns + PATH_COLUMNS
    # Spec 0030: track map database (state -1 off / 0 search / 1 build / 2 on, recognised
    # track, RMS heading error of the samples, candidates left; empty when map_db is off)
    # and the time spent in drive_example() this step (ms).
    MAPDB_COLUMNS= ['mapdb_state', 'mapdb_track', 'mapdb_rms', 'mapdb_cands', 'drive_ms']
    columns= columns + MAPDB_COLUMNS
    # Spec 0041: race position and the 'opponents' sensor (nearest car: distance m and sector 0..35;
    # nearest within +-30 deg ahead, 60..120 deg either side, +-30 deg behind; 200 = none), then the
    # opponent logic of this step (empty when it did not run): cars tracked, lead car (ds m, closing
    # m/s), following speed limit (km/h), line offset and its target (m, > 0 = left), bounds of the
    # commanded line from cars alongside (m from the centre line).
    OPP_COLUMNS= ['racePos', 'opp_min', 'opp_min_i', 'opp_front', 'opp_side', 'opp_rear']
    # Spec 0042: opponent net outputs (after tanh: offset, following, speed cap; empty when it did not run).
    # Spec 0043: speed cap of the shifted line (km/h) and the overtake estimate into a slow corner (1/0).
    OPP_STATE_COLUMNS= ['opp_n', 'opp_lead_ds', 'opp_lead_cl', 'opp_vlim', 'opp_q', 'opp_qt', 'opp_lo', 'opp_hi',
                        'opp_nn_dq', 'opp_nn_vk', 'opp_nn_vs', 'opp_qlv', 'opp_qlok',
                        'opp_tc', 'opp_rho']  # spec 0045: time to catch the car ahead (s), its pace ratio
    columns= columns + OPP_COLUMNS + OPP_STATE_COLUMNS
    # Spec 0044: contact_observe() of this step ('' = no car near; 0 near, 1 contact = damage grew
    # with a car near, 2 window after a contact: events of the lap / plan learning are ignored).
    CONTACT_COLUMNS= ['learn_contact']
    columns= columns + CONTACT_COLUMNS
    # Spec 0046: '' = the answer of this step was sent; 1 not sent by client_resync, 2 by echo_resync.
    SYNC_COLUMNS= ['not_sent']
    columns= columns + SYNC_COLUMNS
    # Spec 0047: overtake decision of this step (empty without a car ahead on our line): state (-1 no side free /
    # no room, 0 wait, 1 attack with a chance, 2 around a slow car, 3 exploration, 4 rule of spec 0046; opp_plan() of spec 0055: 0 follow,
    # -1 no new attack yet, 1 attack, 5 beside the car, 6 dropping back), result of the
    # simulation (m past / short of a pass, time of the pass s, time until we reach the car s), distance to our
    # next braking point and to the slowest point of that corner (m), planned speed there (km/h), the car ahead:
    # lateral position (m, > 0 = left), room left / right of it (m to the edge limit), speed (km/h), its speed /
    # plan at the same place; cars passed so far (minus those that passed us). Then always: off-track mode
    # (1 = off_soft) and rival window (2 = shifted line, errors are not learned; 1 = a car near).
    ATT_COLUMNS= ['at_state', 'at_gain', 'at_tpass', 'at_treach', 'at_dbrake', 'at_dcorner', 'at_vcorner', 'at_n',
                  'at_rl', 'at_rr', 'at_vo', 'at_pace', 'at_passed', 'off_mode', 'rival']
    columns= columns + ATT_COLUMNS

    def __init__(self, path):
        self.path= path
        folder= os.path.dirname(path)
        if folder and not os.path.isdir(folder):
            os.makedirs(folder)
        self.f= open(path, 'w', newline='', encoding='utf-8')
        self.w= csv.writer(self.f)
        self.w.writerow(self.columns)
        self.closed= False
        # Summary state.
        self.steps= 0
        self.last= None             # Last logged sensor snapshot (dict).
        self.max_speed= None        # (speedX, distFromStart, curLapTime)
        self.first_offtrack= None   # (distFromStart, speedX, curLapTime, step)
        self.offtrack_steps= 0
        self.offtrack_events= 0     # Number of separate excursions.
        self.was_offtrack= False
        self.first_damage= None     # (distFromStart, speedX, curLapTime, step, damage)
        self.prev_damage= None
        self.prev_last_lap= None
        self.laps= []               # Completed lap times, s.
        self.params_note= None      # Optional one-line driver params description.

    def log(self, S, R, diag=None, extra=None, opp=None, contact='', not_sent='', att=None):
        '''S = server state dict (c.S.d), R = driver action dict (c.R.d),
        diag = spec 0027 path diagnostics tuple (PATH_COLUMNS order, may be shorter) or None,
        extra = spec 0030 tuple (MAPDB_COLUMNS order, may be shorter) or None,
        opp = spec 0041 tuple (OPP_STATE_COLUMNS order, may be shorter) or None,
        contact = spec 0044 value of the learn_contact column, not_sent = spec 0046 column,
        att = spec 0047 tuple (ATT_COLUMNS order, may be shorter) or None.'''
        self.steps+= 1
        track= S.get('track')
        if type(track) is list and len(track) > LOG_TRACK_AHEAD_IDX:
            track_ahead= track[LOG_TRACK_AHEAD_IDX]
            track_min= min(track)
        else:
            track_ahead, track_min= '', ''
        n_rays= len(TRACK_SENSOR_ANGLES)
        if type(track) is list and len(track) == n_rays:
            rays= list(track)
        else:
            rays= [''] * n_rays
        cur_lap= S.get('curLapTime', 0)
        last_lap= S.get('lastLapTime', 0)
        dfs= S.get('distFromStart', 0)
        speed= S.get('speedX', 0)
        tpos= S.get('trackPos', 0)
        damage= S.get('damage', 0)
        self.w.writerow([self.steps, cur_lap, last_lap, dfs,
                         S.get('distRaced', ''), speed, S.get('speedY', ''),
                         tpos, S.get('angle', ''), track_ahead, track_min,
                         S.get('rpm', ''), S.get('gear', ''), damage,
                         R.get('steer', ''), R.get('accel', ''),
                         R.get('brake', ''), R.get('gear', ''),
                         S.get('z', ''), S.get('speedZ', '')] + rays
                        + [('%.4g' % x if isinstance(x, float) else x) for x in (diag or ())]
                        + [''] * (len(self.PATH_COLUMNS) - len(diag or ()))
                        + [('%.4g' % x if isinstance(x, float) else x) for x in (extra or ())]
                        + [''] * (len(self.MAPDB_COLUMNS) - len(extra or ()))
                        + opp_sensor_cols(S)
                        + [('%.4g' % x if isinstance(x, float) else x) for x in (opp or ())]
                        + [''] * (len(self.OPP_STATE_COLUMNS) - len(opp or ()))
                        + [contact, not_sent]
                        + [('%.4g' % x if isinstance(x, float) else x) for x in (att or ())]
                        + [''] * (len(self.ATT_COLUMNS) - len(att or ())))
        if self.steps % LOG_FLUSH_EVERY == 0:
            self.f.flush()
        # -- Summary bookkeeping --
        self.last= dict(S)
        if self.max_speed is None or speed > self.max_speed[0]:
            self.max_speed= (speed, dfs, cur_lap)
        off= abs(tpos) > OFFTRACK_TRACKPOS
        if off:
            self.offtrack_steps+= 1
            if not self.was_offtrack:
                self.offtrack_events+= 1
            if self.first_offtrack is None:
                self.first_offtrack= (dfs, speed, cur_lap, self.steps)
        self.was_offtrack= off
        if self.prev_damage is not None and damage > self.prev_damage:
            if self.first_damage is None:
                self.first_damage= (dfs, speed, cur_lap, self.steps, damage)
        self.prev_damage= damage
        # A lap is completed when lastLapTime changes to a new positive value.
        if self.prev_last_lap is not None and last_lap != self.prev_last_lap and last_lap > 0:
            self.laps.append(last_lap)
        self.prev_last_lap= last_lap

    def summary(self):
        out= ['===== Run summary (%s) =====' % self.path]
        if self.params_note:
            out.append('params:           %s' % self.params_note)
        out.append('steps logged:     %d (~%.1f s)' % (self.steps, self.steps / 50.0))
        if not self.steps:
            out.append('no data received from server.')
            return '\n'.join(out)
        L= self.last
        out.append('distRaced total:  %.1f m' % L.get('distRaced', 0))
        out.append('last position:    distFromStart %.1f m, curLapTime %.2f s'
                   % (L.get('distFromStart', 0), L.get('curLapTime', 0)))
        out.append('max speedX:       %.1f km/h at distFromStart %.1f m (curLapTime %.2f s)'
                   % self.max_speed)
        if self.first_offtrack:
            out.append('first off-track:  distFromStart %.1f m, speedX %.1f km/h, curLapTime %.2f s (step %d)'
                       % self.first_offtrack)
        else:
            out.append('first off-track:  none')
        out.append('off-track steps:  %d (%d excursions, |trackPos| > %.2f)'
                   % (self.offtrack_steps, self.offtrack_events, OFFTRACK_TRACKPOS))
        if self.first_damage:
            out.append('first damage:     distFromStart %.1f m, speedX %.1f km/h, curLapTime %.2f s (step %d, damage %.0f)'
                       % self.first_damage)
        else:
            out.append('first damage:     none')
        out.append('total damage:     %.0f' % L.get('damage', 0))
        if self.laps:
            out.append('laps completed:   %d -> %s' % (len(self.laps),
                       ', '.join(['%.3f s' % t for t in self.laps])))
            out.append('best lap:         %.3f s' % min(self.laps))
        else:
            out.append('laps completed:   0')
        return '\n'.join(out)

    def close(self):
        '''Flush and close the CSV, print the summary. Safe to call twice.'''
        if self.closed: return
        self.closed= True
        try:
            self.f.flush()
            self.f.close()
        finally:
            print(self.summary())

def braking_speed(v_c, d, decel, decel_low, v_ref):
    '''Highest speed (m/s) from which the car can slow down to v_c (m/s) within
    d (m), spec 0019. All speeds in m/s, decelerations in m/s^2.
    Model: a(v) = a0 + k*v^2 for v < v_ref, a(v) = decel for v >= v_ref,
    with a0 = decel_low and k = (decel - a0) / v_ref^2 (continuous at v_ref).
    Braking distance from v down to v_c is integral(v dv / a(v)); inverted:
      below v_ref: v^2 = ((a0 + k*v_c^2) * exp(2*k*d) - a0) / k   for d <= d1,
      d1 = ln(decel / (a0 + k*v_c^2)) / (2*k) = distance from v_ref down to v_c;
      beyond d1:   v^2 = v_ref^2 + 2*decel*(d - d1)  (constant decel part).
    decel_low >= decel (or v_c >= v_ref) gives the old constant-decel formula
    v^2 = v_c^2 + 2*decel*d exactly. Returns v^2 (m^2/s^2).'''
    if decel_low >= decel or v_c >= v_ref or v_ref <= 0:
        return v_c*v_c + 2*decel*d
    a0= max(decel_low, 0.1)
    k= (decel - a0) / (v_ref*v_ref)
    a_c= a0 + k*v_c*v_c
    d1= math.log(decel / a_c) / (2*k)
    if d <= d1:
        return (a_c*math.exp(2*k*d) - a0) / k
    return v_ref*v_ref + 2*decel*(d - d1)

def outward_speed(speed_x, speed_y, angle, tpos):
    '''Lateral speed (same units as speed_x) away from the track centre line,
    > 0 = the car is moving toward the nearer edge (spec 0019).
    Conventions (scr_server.cpp / simuv2): trackPos > 0 = left of the centre;
    speedX/speedY are in the car frame, speedY > 0 = to the left;
    angle = track direction - car yaw, so angle > 0 = the car points to the
    right of the track axis. Track-frame lateral speed (> 0 = to the left,
    i.e. trackPos growing) = -speedX*sin(angle) + speedY*cos(angle).'''
    v_left= -speed_x*math.sin(angle) + speed_y*math.cos(angle)
    return v_left if tpos >= 0 else -v_left

def slip_angle_deg(speed_x, speed_y):
    '''Body slip angle beta (deg) = atan2(speedY, speedX) in the car frame,
    > 0 = the car slides to the left of where its nose points (spec 0023).
    None below SLIP_MIN_SPEED (and in reverse): at low speed the ratio is noise.
    With speedX > 0 the result is strictly inside -90..90.'''
    if speed_x <= SLIP_MIN_SPEED:
        return None
    return math.degrees(math.atan2(speed_y, speed_x))

def corner_radius(track, angle, width=TRACK_WIDTH_DEFAULT):
    '''Centre-line radius of the tightest corner seen by the range finders
    (spec 0020). Returns (R, w): R in m (CORNER_R_MIN..CORNER_R_MAX) or None
    when no curved edge is visible (straight, or the corner is not in view yet:
    the caller then keeps v_corner); w = track width measured this step (m) or
    None (measured only on straight edges, see 5.). `width` = current estimate.
    1. Ray i ends at an edge point; in the track frame (x along the track axis,
       y to the left, car at the origin) its direction is
       phi_i = -(angle + sensor_angle_i)  (sensors.cpp: relative angle = angle + sensor
       angle, sensor angle < 0 = left), point = L_i*(cos phi_i, sin phi_i).
       Rays >= SENSOR_NO_HIT reached no edge and are skipped.
    2. Rays left of the longest ray hit the left edge, rays right of it hit the
       right edge (the longest ray itself is ambiguous and skipped). Each group is
       ordered from the outermost ray (nearest point) inward, i.e. forward along
       its edge.
    3. Every three consecutive points of a group give the signed Menger curvature
       kappa = 2*cross(b - a, c - b) / (|ab|*|bc|*|ac|)  (> 0 = edge bends left),
       exact for points on one circular arc of the edge; |kappa| < 1/CORNER_R_MAX
       counts as straight.
    4. Edge radius -> centre line: the left edge is the inner one in a left bend
       (kappa > 0), the right edge in a right bend, so
       R = 1/|kappa| + side*sign(kappa)*width/2, side = +1 left edge, -1 right edge.
       R of a triple counts only if the next triple of the group agrees within
       CORNER_AGREE (the pair gives the larger R). Result = min R over the pairs.
    5. Width: if the outermost rays (-45 / +45 deg) are in different groups and the
       nearest triple of both groups is straight (|kappa| < 1/CORNER_WIDTH_R),
       w = y(left point) - y(right point).'''
    n= len(track)
    if n != len(TRACK_SENSOR_ANGLES):
        return None, None
    pts= []
    for i in range(n):
        L= track[i]
        if 0.0 < L < SENSOR_NO_HIT:
            phi= -(angle + math.radians(TRACK_SENSOR_ANGLES[i]))
            pts.append((L*math.cos(phi), L*math.sin(phi)))
        else:
            pts.append(None)
    i_long= max(range(n), key=lambda i: (track[i], -abs(TRACK_SENSOR_ANGLES[i])))
    r_best= None
    near_straight= 0            # groups whose nearest triple is straight
    for side, idx in ((1.0, range(0, i_long)), (-1.0, range(n-1, i_long, -1))):
        g= [pts[i] for i in idx if pts[i] is not None]
        rs= []                  # centre-line radius per triple, None = straight / unusable
        for j in range(len(g) - 2):
            (ax, ay), (bx, by), (cx, cy)= g[j], g[j+1], g[j+2]
            ab= math.hypot(bx - ax, by - ay)
            bc= math.hypot(cx - bx, cy - by)
            ac= math.hypot(cx - ax, cy - ay)
            if ac < CORNER_MIN_CHORD or ab <= 0.0 or bc <= 0.0:
                rs.append(None)
                continue
            kappa= 2.0*((bx - ax)*(cy - by) - (by - ay)*(cx - bx)) / (ab*bc*ac)
            if j == 0 and abs(kappa)*CORNER_WIDTH_R < 1.0:
                near_straight+= 1
            if abs(kappa)*CORNER_R_MAX <= 1.0:
                rs.append(None)
                continue
            rs.append(1.0/abs(kappa) + side*math.copysign(0.5*width, kappa))
        # A radius counts only if the next (overlapping) triple agrees within
        # CORNER_AGREE: rejects triples straddling a straight/arc joint or two
        # edges, and single noisy rays. The pair gives the larger of the two.
        for j in range(len(rs) - 1):
            r1, r2= rs[j], rs[j+1]
            if r1 is None or r2 is None or r1 <= 0.0 or r2 <= 0.0:
                continue
            lo, hi= min(r1, r2), max(r1, r2)
            if hi - lo <= CORNER_AGREE*lo and (r_best is None or hi < r_best):
                r_best= hi
    w= None
    if (near_straight == 2 and 0 < i_long < n-1
            and pts[0] is not None and pts[-1] is not None):
        w= pts[0][1] - pts[-1][1]
        if not TRACK_WIDTH_MIN <= w <= TRACK_WIDTH_MAX:
            w= None
    if r_best is not None:
        r_best= clip(r_best, CORNER_R_MIN, CORNER_R_MAX)
    return r_best, w

def corner_ahead(track, angle, tpos, r, width, r_max):
    '''Direction of the next corner and distance to it from the range finders
    (spec 0024). `r` = corner_radius() result (m or None), `width` = track
    width estimate (m). Returns (turn, d): turn = +1 left / -1 right / 0 none;
    d = 0.0 in the arc, metres to the corner start on the approach, None if no
    corner is in view. Same edge points as corner_radius() (track frame, x along
    the track axis, y to the left):
    1. turn = sign of the track-frame direction of the longest ray
       phi = -(angle + sensor_angle): the free road bends that way.
    2. Inner edge = the rays on the `turn` side of the longest ray, ordered from
       the outermost ray (nearest point) forward.
    3. In the arc: the nearest three inner points bend toward `turn` (signed
       Menger curvature, edge radius < r_max). Fewer than 3 inner points (tight
       corner, the longest ray is one of the outermost) with |phi| > LINE_TURN_DEG
       counts as in the arc too.
    4. Approach (needs r < r_max): the ray closest to the track axis ends at the
       outer wall of the corner, D = its length projected on the axis. For an arc
       of centre-line radius r starting at distance d, with the car at lateral
       offset y = tpos*width/2 the axis meets the outer edge at
       D = d + sqrt((r + width/2)^2 - (r - turn*y)^2), so
       d = max(0, D - sqrt(...)). D >= SENSOR_NO_HIT -> nothing in view.
    No corner found -> (0, None).'''
    n= len(track)
    if n != len(TRACK_SENSOR_ANGLES):
        return 0, None
    i_long= max(range(n), key=lambda i: (track[i], -abs(TRACK_SENSOR_ANGLES[i])))
    phi= -(angle + math.radians(TRACK_SENSOR_ANGLES[i_long]))
    if phi == 0.0:
        return 0, None
    turn= 1 if phi > 0 else -1
    idx= range(0, i_long) if turn > 0 else range(n-1, i_long, -1)
    g= []
    for i in idx:
        L= track[i]
        if 0.0 < L < SENSOR_NO_HIT:
            a= -(angle + math.radians(TRACK_SENSOR_ANGLES[i]))
            g.append((L*math.cos(a), L*math.sin(a)))
    if len(g) < 3:
        if abs(phi) > math.radians(LINE_TURN_DEG):
            return turn, 0.0
        return 0, None
    (ax, ay), (bx, by), (cx, cy)= g[0], g[1], g[2]
    ab= math.hypot(bx - ax, by - ay)
    bc= math.hypot(cx - bx, cy - by)
    ac= math.hypot(cx - ax, cy - ay)
    if ac >= CORNER_MIN_CHORD and ab > 0.0 and bc > 0.0:
        kappa= 2.0*((bx - ax)*(cy - by) - (by - ay)*(cx - bx)) / (ab*bc*ac)
        if turn*kappa > 0 and abs(kappa)*r_max > 1.0:
            return turn, 0.0
    if r is None or r >= r_max:
        return 0, None
    i_ax= min(range(n), key=lambda i: abs(angle + math.radians(TRACK_SENSOR_ANGLES[i])))
    D= track[i_ax]
    if not 0.0 < D < SENSOR_NO_HIT:
        return 0, None
    D*= math.cos(angle + math.radians(TRACK_SENSOR_ANGLES[i_ax]))
    hw= 0.5*width
    off= math.sqrt(max(0.0, (r + hw)**2 - (r - turn*tpos*hw)**2))
    return turn, max(0.0, D - off)

def racing_line(st, P, track, angle, tpos, r, width, speed):
    '''Lateral position (trackPos units, > 0 = left) the car should follow this
    step (spec 0024). Phases from corner_ahead() (r = corner_radius() result,
    width = track width estimate): in the arc -> turn*line_in (apex); approach
    within line_lead m of a corner with radius below line_r_max -> -turn*line_out
    (outside); after an arc, for line_exit_len m -> -turn*line_exit; else 0.
    The target is clamped to |.| <= min(line_max, edge_pos - LINE_EDGE_MARGIN)
    and the returned position moves toward it by at most line_rate per step.
    State lives in st['line'].'''
    L= st.get('line')
    if L is None:
        L= st['line']= {'pos': 0.0, 'turn': 0, 'exit_left': 0.0}
    turn, d= corner_ahead(track, angle, tpos, r, width, P['line_r_max'])
    target= 0.0
    if turn != 0 and d is not None and d <= 0.0:
        target= turn*P['line_in']
        L['turn']= turn
        L['exit_left']= max(0.0, P['line_exit_len'])
    elif turn != 0 and d is not None and d <= P['line_lead']:
        target= -turn*P['line_out']
        L['exit_left']= 0.0         # a new corner comes first
    elif L['turn'] != 0 and L['exit_left'] > 0.0:
        target= -L['turn']*P['line_exit']
        L['exit_left']-= max(0.0, speed) / 3.6 * LINE_STEP_S
    else:
        L['turn']= 0
    lim= max(0.0, min(P['line_max'], P['edge_pos'] - LINE_EDGE_MARGIN))
    target= clip(target, -lim, lim)
    rate= max(0.0, P['line_rate'])
    L['pos']+= clip(target - L['pos'], -rate, rate)
    return L['pos']

def contact_observe(st, P, S):
    '''Spec 0044: contact bookkeeping of one step (state in st['contact'], before learn_observe() /
    map_observe()). A car is near if the 'opponents' sensor has one closer than learn_contact_dist
    now or did within learn_contact_steps steps; damage growing while a car is near is a contact,
    and for learn_contact_hold steps after it no event is learned. Sets C['skip'] (events of this
    step are not learned) and C['diag'] (--log column learn_contact: '' nothing, 0 near, 1 contact,
    2 after a contact). With learn_contact_dist <= 0 or no car near, C['skip'] stays False.'''
    C= st.get('contact')
    if C is None:
        C= st['contact']= {'near': 0, 'hold': 0, 'dmg_prev': None, 'skip': False, 'diag': ''}
    dmg= S.get('damage', 0.0)
    dmg_up= C['dmg_prev'] is not None and dmg > C['dmg_prev']
    C['dmg_prev']= dmg
    C['skip']= False
    C['diag']= ''
    if P['learn_contact_dist'] <= 0:
        return C
    o= S.get('opponents')
    if type(o) is list and o and min(o) < P['learn_contact_dist']:
        C['near']= max(1, int(P['learn_contact_steps']))
    elif C['near'] > 0:
        C['near']-= 1
    if dmg_up and C['near'] > 0:
        C['hold']= max(0, int(P['learn_contact_hold']))
        C['skip']= True
        C['diag']= 1
    elif C['hold'] > 0:
        C['hold']-= 1
        C['skip']= True
        C['diag']= 2
    elif C['near'] > 0:
        C['diag']= 0
    return C

def rival_observe(st, P, S):
    '''Spec 0047: st['rival'] = steps left of the rival window: the line is shifted by more than rival_q (last
    step's offset), and rival_hold steps after that; st['near'] = the same for a car nearer than rival_dist (counts
    for off_soft only: an error on our own line is one of the track, also with a car near). Solo: always 0.'''
    O= st.get('opp')
    o= S.get('opponents')
    if O is not None and abs(O['q']) > P['rival_q']:
        st['rival']= max(1, int(P['rival_hold']))
    elif st.get('rival', 0) > 0:
        st['rival']-= 1
    if type(o) is list and o and min(o) < P['rival_dist']:
        st['near']= max(1, int(P['rival_hold']))
    elif st.get('near', 0) > 0:
        st['near']-= 1

def solo_observe(st, P, S):
    '''Spec 0059: st['race'] = '' while the car is certainly alone, else the reason; once set it stays for the run.
    Alone: all sectors of 'opponents' read the sensor limit (no car within OPP_RANGE_MAX) and we are first.
    Anything unclear (sensor missing, incomplete, not numbers) counts as a race.'''
    if st.get('race'):
        return
    o, pos= S.get('opponents'), S.get('racePos')
    if type(o) is not list or len(o) != OPP_SECTORS or any(type(x) is not float for x in o) or type(pos) is not float:
        st['race']= 'no sensor'
    elif min(o) < OPP_RANGE_MAX:
        st['race']= 'car at %.0f m' % min(o)
    elif pos > 1:
        st['race']= 'place %d' % pos
    else:
        st['race']= ''
        return
    st['race']+= ' (distRaced %.0f m)' % S.get('distRaced', 0.0)

def learn_observe(st, P, S, reversing):
    '''Learning over laps (spec 0020): bookkeeping of one step. Detects a new
    lap (distFromStart drops by more than half) -> learns the track length,
    raises by learn_up the caps that had no event during the lap; records a bad
    event (onset of: damage grew, |trackPos| > learn_edge_pos, |angle| >
    learn_slip_angle, |slip angle beta| > learn_beta (spec 0023, only above
    SLIP_MIN_SPEED); not while reversing, at most one per
    LEARN_REFRACTORY_STEPS) as cap = max(v_min, speedX - learn_down) on the bins
    of [p - learn_back, p]. Spec 0044: an event in a contact step / window of
    contact_observe() is not learned (learn_contact_lap: its caps go to
    L['tcaps'] and are dropped at the line). State lives in st['learn'].'''
    L= st.get('learn')
    if L is None:
        L= st['learn']= {'caps': {}, 'lowered': set(), 'track_len': 0.0, 'dfs_max': 0.0,
                         'dfs_prev': None, 'dmg_prev': None, 'bad_prev': False,
                         'since': LEARN_REFRACTORY_STEPS}
    caps= L['caps']
    dfs= S.get('distFromStart', 0.0)
    binw= max(1.0, P['learn_bin'])
    prev= L['dfs_prev']
    if prev is not None and prev > LEARN_WRAP_MIN_DIST and prev - dfs > 0.5*prev:
        # Crossed the start line: the max distFromStart seen is the track length.
        L['track_len']= max(L['track_len'], L['dfs_max'])
        L['dfs_max']= 0.0
        if L.get('tcaps'):
            L['tcaps']= {}      # spec 0044: caps from contacts end at the line
        if P['learn_up'] > 0:
            for b in list(caps):
                if b not in L['lowered']:
                    caps[b]+= P['learn_up']
                    if caps[b] >= P['v_max']:
                        del caps[b]
        L['lowered'].clear()
    L['dfs_max']= max(L['dfs_max'], dfs)
    L['dfs_prev']= dfs
    dmg= S.get('damage', 0.0)
    dmg_up= L['dmg_prev'] is not None and dmg > L['dmg_prev']
    L['dmg_prev']= dmg
    bad= (dmg_up or abs(S['trackPos']) > P['learn_edge_pos']
          or abs(S['angle']) > P['learn_slip_angle'])
    if not bad and P['learn_beta'] < 90.0:
        # Spec 0023: losing lateral grip (body slip angle) is a bad event too.
        beta= slip_angle_deg(S['speedX'], S.get('speedY', 0.0))
        bad= beta is not None and abs(beta) > P['learn_beta']
    L['since']+= 1
    # Spec 0044: no event from a contact (or right after one). bad_prev below still follows `bad`,
    # so an event that started then is not recorded when the contact window ends.
    skip= st['contact']['skip'] if 'contact' in st else False
    tmp= skip and P['learn_contact_lap'] > 0.5     # spec 0044: such an event caps this lap only
    if not skip and P['learn_rival'] > 0.5 and st.get('rival', 0) > 0:
        skip, tmp= True, P['learn_rival_lap'] > 0.5     # spec 0047: an error of the overtake, not of the track
    if bad and not L['bad_prev'] and not reversing and L['since'] >= LEARN_REFRACTORY_STEPS and (tmp or not skip):
        L['since']= 0
        cap= max(P['v_min'], S['speedX'] - P['learn_down'])
        tl= L['track_len']
        dst= L.setdefault('tcaps', {}) if tmp else caps
        for b in range(int(math.floor((dfs - max(0.0, P['learn_back'])) / binw)),
                       int(math.floor(dfs / binw)) + 1):
            if b < 0:
                if tl <= 0:
                    continue        # lap 1 before the line: nothing behind the start yet
                b= int((b*binw + tl) // binw)
            if cap < dst.get(b, float('inf')):
                dst[b]= cap
            if not tmp:
                L['lowered'].add(b)
    L['bad_prev']= bad

def learn_speed(st, P, dfs):
    '''Highest speed (km/h) that still respects every learned cap within
    LEARN_LOOKAHEAD ahead (spec 0020): min over capped bins b of
    sqrt(braking_speed(cap_b, distance to the start of b)); None if no cap
    applies. Bins behind the car wrap over the line once the track length is known.'''
    L= st.get('learn')
    if not L or not (L['caps'] or L.get('tcaps')):
        return None
    binw= max(1.0, P['learn_bin'])
    tl= L['track_len']
    v_ref= P['decel_ref_speed'] / 3.6
    best= None
    items= L['caps'].items()
    if L.get('tcaps'):          # spec 0044: caps of contacts on this lap
        items= list(items) + list(L['tcaps'].items())
    for b, cap in items:
        d= b*binw - dfs
        if d < 0:
            if d > -binw:
                d= 0.0              # the car is inside this bin
            elif tl > 0:
                d+= tl
                if d < 0:
                    continue
            else:
                continue
        if d > LEARN_LOOKAHEAD:
            continue
        v2= braking_speed(cap / 3.6, d, P['decel'], P['decel_low'], v_ref)
        if best is None or v2 < best:
            best= v2
    if best is None:
        return None
    return math.sqrt(max(0.0, best)) * 3.6

def map_store(M, binw, a, b, kappa):
    '''Spec 0026: add one curvature sample = mean kappa over the centre-line
    interval [a, b] (m of distFromStart, may run past the line) to the bins it
    overlaps, weight = overlap / (b - a)^MAP_W_POW (shorter = sharper samples
    count more). Bins are int(s / binw); s is folded
    over the track length once it is known (before that, at plan time).'''
    L= M['track_len']
    span= b - a
    acc= M['acc']
    for i in range(int(math.floor(a / binw)), int(math.floor(b / binw)) + 1):
        o= min(b, (i + 1)*binw) - max(a, i*binw)
        if o <= 0.0:
            continue
        mid= max(a, i*binw) + 0.5*o
        if L > 0:
            mid%= L
        key= int(mid // binw)
        w= o / span**MAP_W_POW
        e= acc.get(key)
        if e is None:
            acc[key]= [w, w*kappa]
        else:
            e[0]+= w
            e[1]+= w*kappa

def map_add(M, binw, dfs, track, angle, tpos, width, live=None):
    '''Spec 0026: centre-line curvature samples from this step's range finders
    (also appended as (s_start, s_end, kappa) to `live` if it is a list).
    Edge points and the left/right grouping are those of corner_radius() (track
    frame: x along the track axis at the car, y to the left). Along each edge
    group (outermost ray first = forward along the edge):
    1. chord j between consecutive edge points has the heading th_j = atan2(dy, dx)
       = edge heading (exact at the arc midpoint for a circular edge); an edge
       and the centre line have the same heading at the same distFromStart, and
       the track axis at the car has heading 0 (the frame of 'angle').
    2. the centre-line point beside the chord midpoint m_j is
       c_j = m_j - n*(-sin th_j, cos th_j), n = +width/2 (left edge) / -width/2;
       its distance along the centre line s_j = s_(j-1) + |c_j - c_(j-1)|, starting
       from the centre-line point at the car (0, -trackPos*width/2), s = 0, th = 0.
    3. kappa = (th_j - th_(j-1)) / (s_j - s_(j-1)) is the exact mean curvature
       over [s_(j-1), s_j]; kept if that interval is <= MAP_SPAN_MAX long, ends
       within MAP_AHEAD_MAX and |kappa| <= MAP_KAPPA_MAX; stored at dfs + s.
    A group stops when its centre points stop moving forward.'''
    n= len(track)
    if n != len(TRACK_SENSOR_ANGLES):
        return
    pts= []
    for i in range(n):
        Lr= track[i]
        if 0.0 < Lr < SENSOR_NO_HIT:
            phi= -(angle + math.radians(TRACK_SENSOR_ANGLES[i]))
            pts.append((Lr*math.cos(phi), Lr*math.sin(phi)))
        else:
            pts.append(None)
    i_long= max(range(n), key=lambda i: (track[i], -abs(TRACK_SENSOR_ANGLES[i])))
    hw= 0.5*width
    for side, idx in ((1.0, range(0, i_long)), (-1.0, range(n-1, i_long, -1))):
        g= [pts[i] for i in idx if pts[i] is not None]
        s_prev, th_prev= 0.0, 0.0
        cx_prev, cy_prev= 0.0, -tpos*hw
        for j in range(len(g) - 1):
            (ax, ay), (bx, by)= g[j], g[j+1]
            dx, dy= bx - ax, by - ay
            if dx*dx + dy*dy < CORNER_MIN_CHORD*CORNER_MIN_CHORD:
                continue
            th= math.atan2(dy, dx)
            nx= side*hw
            cx= 0.5*(ax + bx) + nx*math.sin(th)
            cy= 0.5*(ay + by) - nx*math.cos(th)
            ex, ey= cx - cx_prev, cy - cy_prev
            if ex*math.cos(th_prev) + ey*math.sin(th_prev) <= 0.0:
                break               # not forward along the track: rays crossed to another edge
            s= s_prev + math.hypot(ex, ey)
            if s > MAP_AHEAD_MAX:
                break
            span= s - s_prev
            if span <= MAP_SPAN_MAX:
                dth= th - th_prev
                if dth > math.pi:
                    dth-= 2*math.pi
                elif dth < -math.pi:
                    dth+= 2*math.pi
                kappa= dth / span
                if abs(kappa) <= MAP_KAPPA_MAX:
                    map_store(M, binw, dfs + s_prev, dfs + s, kappa)
                    if live is not None:
                        live.append((s_prev, s, kappa))
            s_prev, th_prev, cx_prev, cy_prev= s, th, cx, cy

def map_smooth_circ(x, h):
    '''Circular moving average of list x over 2*h + 1 entries.'''
    N= len(x)
    if h <= 0 or N < 3:
        return list(x)
    h= min(h, (N - 1) // 2)
    win= 2*h + 1
    s= sum(x[i % N] for i in range(-h, h + 1))
    out= [0.0]*N
    for i in range(N):
        out[i]= s / win
        s+= x[(i + h + 1) % N] - x[(i - h) % N]
    return out

def map_plan(M, P, width=None):
    '''Spec 0026: speed profile and racing line for the next lap from the map.
    Returns None (-> reactive driving) if the track length is unknown or fewer
    than MAP_MIN_COVER of the bins have samples. Steps:
    1. fold the bins over the track length L, N = ceil(L / map_bin) bins (the last
       one shorter); empty bins are interpolated (circular), then a moving average
       over map_smooth m;
    2. corner limit v_lim = sqrt(f*mu / max(k - f*aero, MAP_KAPPA_EPS)),
       k = max |kappa| over the bins within +-map_peak m (the samples blur the
       start / end of an arc), mu = map_mu, aero = map_aero, f = learned grip
       factor of the bin (1.0); clipped to v_max ('bind' = limited by its own
       curvature, 'keff' = k per bin, for the live check map_live_speed());
    3. backward pass from the slowest bin once around the lap:
       v_b = min(v_b, sqrt(braking_speed(v_(b+1), distance, decel model 0019)));
    4. map_accel > 0: forward pass v_(b+1) = min(v_(b+1), sqrt(v_b^2 + 2*map_accel*distance));
    5. line (if map_line_out/in/exit != 0): corners = runs of bins of one sign
       with |kappa| > 1/line_r_max; exits (line_exit_len m after the arc, not
       past the next corner) -> -turn*map_line_exit, then approaches (line_lead m
       before, not past the previous corner) -> -turn*map_line_out (overwrite
       exits), then arcs: linear -turn*out -> +turn*in at the apex (middle of the
       bins with |kappa| >= MAP_APEX_FRAC * max) -> -turn*exit at the arc end;
       moving average over MAP_LINE_SMOOTH m.
    6. spec 0027, path_on > 0.5 and `width` (track width estimate, m) given:
       minimum-curvature line and its speed profile (path_plan()) replace 'v',
       'bind' and 'line'; 'path' = its geometry for path_steer() (None otherwise).'''
    L= M['track_len']
    if L <= 0:
        return None
    binw= max(1.0, P['map_bin'])
    N= int(math.ceil(L / binw))
    if N < 4:
        return None
    last= L - (N - 1)*binw
    sw= [0.0]*N
    swk= [0.0]*N
    for key, (w, wk) in M['acc'].items():
        s= ((key + 0.5)*binw) % L
        b= min(N - 1, int(s // binw))
        sw[b]+= w
        swk[b]+= wk
    have= [b for b in range(N) if sw[b] > 0.0]
    if len(have) < MAP_MIN_COVER*N:
        return None
    kap= [swk[b] / sw[b] if sw[b] > 0.0 else None for b in range(N)]
    for j in range(len(have)):         # fill gaps (circular linear interpolation)
        b0= have[j]
        b1= have[(j + 1) % len(have)]
        gap= (b1 - b0) % N
        for t in range(1, gap):
            kap[(b0 + t) % N]= kap[b0] + (kap[b1] - kap[b0])*t/gap
    h= int(round(0.5*max(0.0, P['map_smooth']) / binw))
    ks= map_smooth_circ(kap, h)
    dist= [binw]*N                     # centre of bin b -> centre of bin b + 1
    dist[N - 2]= 0.5*(binw + last)
    dist[N - 1]= 0.5*(last + binw)
    vmax= P['v_max'] / 3.6
    f_of= M['f']
    v= [0.0]*N
    bind= [False]*N
    hp= int(round(max(0.0, P['map_peak']) / binw))
    keff= [max(abs(ks[(b + j) % N]) for j in range(-hp, hp + 1)) for b in range(N)]
    for b in range(N):
        f= f_of.get(b, 1.0)
        ka= keff[b]
        den= ka - f*P['map_aero']
        vl= math.sqrt(max(0.0, f*P['map_mu']) / max(den, MAP_KAPPA_EPS))
        if vl < vmax:
            v[b]= vl
            bind[b]= True
        else:
            v[b]= vmax
    i_min= min(range(N), key=lambda b: v[b])
    v_ref= P['decel_ref_speed'] / 3.6
    for t in range(1, N):
        b= (i_min - t) % N
        nb= (b + 1) % N
        vb= math.sqrt(max(0.0, braking_speed(v[nb], dist[b], P['decel'], P['decel_low'], v_ref)))
        if vb < v[b]:
            v[b]= vb
    if P['map_accel'] > 0:
        for t in range(N - 1):
            b= (i_min + t) % N
            nb= (b + 1) % N
            va= math.sqrt(v[b]*v[b] + 2*P['map_accel']*dist[b])
            if va < v[nb]:
                v[nb]= va
    line= None
    lo, li, le= P['map_line_out'], P['map_line_in'], P['map_line_exit']
    if lo != 0 or li != 0 or le != 0:
        line= map_line_profile(ks, N, binw, P, lo, li, le)
    path= None
    if P['path_on'] > 0.5 and width is not None:
        res= path_plan(ks, N, binw, L, last, width, P, f_of)
        if res is not None:
            v, bind, line, path= res
    return {'n': N, 'binw': binw, 'len': L, 'last': last, 'dist': dist,
            'v': [x*3.6 for x in v], 'bind': bind, 'kappa': ks, 'keff': keff, 'line': line,
            'path': path}

def map_line_profile(ks, N, binw, P, lo, li, le):
    '''Lateral target per bin (trackPos units, > 0 = left), see map_plan() step 5.'''
    thr= 1.0 / max(1.0, P['line_r_max'])
    corner= [(1 if k > 0 else -1) if abs(k) > thr else 0 for k in ks]
    if all(c != 0 for c in corner) or all(c == 0 for c in corner):
        return [0.0]*N
    start= next(b for b in range(N) if corner[b] == 0)   # a straight bin: no run wraps over it
    runs= []
    b= start
    for t in range(N):
        i= (start + t) % N
        if corner[i] != 0 and (t == 0 or corner[(i - 1) % N] != corner[i]):
            runs.append([i, i, corner[i]])
        elif corner[i] != 0:
            runs[-1][1]= i
    n_lead= int(round(max(0.0, P['line_lead']) / binw))
    n_exit= int(round(max(0.0, P['line_exit_len']) / binw))
    tgt= [0.0]*N
    nr= len(runs)
    for k, (i0, i1, turn) in enumerate(runs):   # exit: up to the next corner at most
        gap= (runs[(k + 1) % nr][0] - i1 - 1) % N
        for j in range(1, min(n_exit, gap) + 1):
            tgt[(i1 + j) % N]= -turn*le
    for k, (i0, i1, turn) in enumerate(runs):   # approach: back to the previous corner at most
        gap= (i0 - runs[k - 1][1] - 1) % N
        for j in range(1, min(n_lead, gap) + 1):
            tgt[(i0 - j) % N]= -turn*lo
    for i0, i1, turn in runs:
        m= (i1 - i0) % N
        ka= [abs(ks[(i0 + t) % N]) for t in range(m + 1)]
        top= [t for t in range(m + 1) if ka[t] >= MAP_APEX_FRAC*max(ka)]
        apex= (top[0] + top[-1]) // 2   # middle of the tightest part (constant-radius arc: its middle)
        for t in range(m + 1):
            if t <= apex:
                u= t / apex if apex > 0 else 1.0
                y= -lo + (li + lo)*u
            else:
                u= (t - apex) / (m - apex)
                y= li - (li + le)*u
            tgt[(i0 + t) % N]= turn*y
    return map_smooth_circ(tgt, int(round(0.5*MAP_LINE_SMOOTH / binw)))

def path_menger(ax, ay, bx, by, cx, cy):
    '''Signed curvature (1/m, > 0 = left turn) of the circle through a, b, c.'''
    abx, aby= bx - ax, by - ay
    bcx, bcy= cx - bx, cy - by
    acx, acy= cx - ax, cy - ay
    d= (abx*abx + aby*aby)*(bcx*bcx + bcy*bcy)*(acx*acx + acy*acy)
    if d <= 0.0:
        return 0.0
    return 2.0*(abx*bcy - aby*bcx) / math.sqrt(d)

def path_alat(P, v, f):
    '''Spec 0027: lateral grip (m/s^2) at speed v (m/s) with grip factor f:
    f*path_grip*min(path_a0 + path_a2*v^2, path_amax); spec 0036: at least
    f*min(path_mech + path_mech2*v^2, path_amax).'''
    a= f*P['path_grip']*min(P['path_a0'] + P['path_a2']*v*v, P['path_amax'])
    if P['path_mech'] > 0 or P['path_mech2'] > 0:
        a= max(a, f*min(P['path_mech'] + P['path_mech2']*v*v, P['path_amax']))
    return a

def path_v2(g, a0, a2, amax, k):
    '''Spec 0027: v^2 (m^2/s^2) with v^2*k = g*min(a0 + a2*v^2, amax), k > 0:
    min(g*amax / k, g*a0 / (k - g*a2)) (second term only if k > g*a2).'''
    v2= g*amax / k
    den= k - g*a2
    if den > 0.0:
        v2= min(v2, g*a0 / den)
    return v2

def path_vlim(P, k, f):
    '''Spec 0027: highest speed (m/s) on a path of curvature k (1/m) with the
    lateral grip of path_alat(): v^2*|k| = g*min(a0 + a2*v^2, amax), g = f*path_grip
    (path_v2()). Spec 0036: with the second model the larger of both speeds (the
    grip is the max of both models, so its feasible speeds are the union).'''
    k= max(abs(k), MAP_KAPPA_EPS)
    v2= path_v2(f*P['path_grip'], P['path_a0'], P['path_a2'], P['path_amax'], k)
    if P['path_mech'] > 0 or P['path_mech2'] > 0:
        v2= max(v2, path_v2(f, P['path_mech'], P['path_mech2'], P['path_amax'], k))
    return math.sqrt(max(0.0, v2))

def path_run(gen):
    '''Run a planning generator (path_line_gen(), path_plan_gen(), map_plan_job())
    to the end in one go and return its result.'''
    try:
        while True:
            next(gen)
    except StopIteration as done:
        return done.value

def path_line(cx, cy, nx, ny, nmax):
    '''Spec 0027: path_line_gen() in one go (offline use / tests); nmax = one limit (m).'''
    return path_run(path_line_gen(cx, cy, nx, ny, [nmax]*len(cx)))

def path_line_gen(cx, cy, nx, ny, nmax):
    '''Spec 0027 (generator: yields every PATH_WORK_STEP node updates, returns
    the lanes): minimum-curvature line through a closed ring of nodes. Node i
    moves along its unit normal (nx, ny) by lane[i] in -nmax[i]..nmax[i] (m, > 0 =
    left; spec 0049: one limit per node) from its centre-line point (cx, cy). Relaxation as in the K1999 TORCS
    robot (R. Coulom): each node in turn gets the curvature of the circle through
    it and its two neighbours equal to the length-weighted mean of the
    neighbours' curvatures (at the minimum of sum kappa^2 the curvature is linear
    between the points where the line touches its limits). The node is put on
    the chord D of its neighbours (lane n0, curvature 0) and moved by
    target / (d kappa / d lane); for a point at fraction t of the chord
    d kappa / d lane = -2*cross(D, N) / (t*(1 - t)*|D|^3) exactly; then clipped.
    Coarse to fine: node strides 2^k .. 1 (the coarsest keeps >= PATH_MIN_NODES
    nodes), PATH_SWEEPS sweeps each; nodes new in a level start linearly
    interpolated. Returns the lanes (m).'''
    Nn= len(cx)
    lane= [0.0]*Nn
    px= list(cx)
    py= list(cy)
    step= 1
    while Nn // (2*step) >= PATH_MIN_NODES:
        step*= 2
    first= True
    work= 0
    while step >= 1:
        idx= list(range(0, Nn, step))
        if not first:
            for i in range(step, Nn, 2*step):   # new nodes: between the coarser ones
                a= i - step
                b= i + step if i + step < Nn else 0
                gap= (b - a) % Nn
                n= lane[a] + (lane[b] - lane[a])*step/gap
                lane[i]= n
                px[i]= cx[i] + n*nx[i]
                py[i]= cy[i] + n*ny[i]
        first= False
        M= len(idx)
        nb= [(idx[q - 2], idx[q - 1], idx[q], idx[(q + 1) % M], idx[(q + 2) % M]) for q in range(M)]
        sq= math.sqrt
        for _ in range(PATH_SWEEPS):
            if work > 0 and work + M > PATH_WORK_STEP:
                work= 0
                yield               # one step's share done
            work+= M
            for aa, a, i, c, cc in nb:
                # neighbours aa, a | node i | c, cc; curvatures at a and c inline (path_menger())
                ax= px[a]; ay= py[a]
                ex= px[c]; ey= py[c]
                ux= ax - px[aa]; uy= ay - py[aa]        # aa -> a
                abx= px[i] - ax; aby= py[i] - ay        # a -> i
                bcx= ex - px[i]; bcy= ey - py[i]        # i -> c
                wx= px[cc] - ex; wy= py[cc] - ey        # c -> cc
                l0s= abx*abx + aby*aby
                l1s= bcx*bcx + bcy*bcy
                d0= (ux*ux + uy*uy)*l0s*((ux + abx)**2 + (uy + aby)**2)
                d1= l1s*(wx*wx + wy*wy)*((bcx + wx)**2 + (bcy + wy)**2)
                if d0 <= 0.0 or d1 <= 0.0:
                    continue
                l0= sq(l0s)
                l1= sq(l1s)
                target= (l1*2.0*(ux*aby - uy*abx)/sq(d0) + l0*2.0*(bcx*wy - bcy*wx)/sq(d1)) / (l0 + l1)
                dx= abx + bcx; dy= aby + bcy            # chord a -> c
                nxi= nx[i]; nyi= ny[i]
                cxi= cx[i]; cyi= cy[i]
                den= dx*nyi - dy*nxi
                d2= dx*dx + dy*dy
                if -1e-9 < den < 1e-9:
                    continue
                n0= (dy*(cxi - ax) - dx*(cyi - ay)) / den
                t= ((cxi + n0*nxi - ax)*dx + (cyi + n0*nyi - ay)*dy) / d2
                if not 0.0 < t < 1.0:
                    continue
                n= n0 - target*t*(1.0 - t)*d2*sq(d2) / (2.0*den)
                nm= nmax[i]
                if n > nm:
                    n= nm
                elif n < -nm:
                    n= -nm
                lane[i]= n
                px[i]= cxi + n*nxi
                py[i]= cyi + n*nyi
        step//= 2
    return lane

def path_plan(ks, N, binw, L, last, width, P, f_of):
    '''Spec 0027: path_plan_gen() in one go (map_plan() with `width`; offline use).'''
    return path_run(path_plan_gen(ks, N, binw, L, last, width, P, f_of))

def map_plan_job(M, P, width):
    '''Spec 0027 (generator, one next() per step from map_observe()): the plan of
    map_plan() (spec 0026 part, 2-3 ms) in the first step, then the line and its
    speed profile (path_plan_gen()) a piece per step. Returns the plan (without
    a line if it cannot be built: the spec 0026 plan), or None.'''
    plan= map_plan(M, P)
    if plan is None:
        return None
    f_of= dict(M['f'])
    yield
    res= yield from path_plan_gen(plan['kappa'], plan['n'], plan['binw'], plan['len'],
                                  plan['last'], width, P, f_of, M.get('tune'))
    if res is not None:
        v, bind, line, path= res
        plan= dict(plan, v=[x*3.6 for x in v], bind=bind, line=line, path=path)
        if path.get('alt') is not None:     # spec 0049
            va, vn, fa= path['alt']
            plan['alt']= dict(plan, v=[x*3.6 for x in va], path=dict(path, v=vn, f=fa))
    return plan

def path_check_speed(P, plan, dfs, speed):
    '''Spec 0029: highest speed (km/h) from which the car still brakes down to
    the planned speed + path_chk_margin at every bin ahead (d m ahead, planned
    v_c) with path_chk_b after a reaction distance r = v*path_brake_t:
    min over d of sqrt((v_c + path_chk_margin)^2 + 2*path_chk_b*max(0, d - r)).
    Bins up to the braking distance from the current speed (+ r, at most
    PATH_CHK_AHEAD) are checked; d = 0 gives the plan here + margin.'''
    vk, N, binw, L= plan['v'], plan['n'], plan['binw'], plan['len']
    v= max(0.0, speed) / 3.6
    b= P['path_chk_b']
    react= v*max(0.0, P['path_brake_t'])
    margin= P['path_chk_margin'] / 3.6
    ahead= min(PATH_CHK_AHEAD, react + v*v / (2.0*b) + binw)
    s= dfs % L
    b0= min(N - 1, int(s // binw))
    best= None
    for j in range(int(ahead // binw) + 2):
        q= (b0 + j) % N
        d= max(0.0, (q*binw + 0.5*binw - s) % L if j else 0.0)
        vc= max(0.0, vk[q] / 3.6 + margin)
        x= vc*vc + 2.0*b*max(0.0, d - react)
        if best is None or x < best:
            best= x
    return math.sqrt(best)*3.6

def path_brake_gen(P, kp, ds, fn, v, bf=None):
    '''Spec 0027 (generator): steps 4 and 5 of path_plan_gen() on the speeds v (m/s, changed in place) of the nodes:
    kp = path curvature, ds = segment lengths, fn = grip factors; spec 0049: bf = braking factors or None.'''
    Nn= len(v)
    e= clip(P['path_ellipse'], 0.0, 1.0)
    i_min= min(range(Nn), key=lambda j: v[j])
    yield
    for t in range(1, Nn):
        if t % PATH_CHUNK == 0:
            yield
        j= (i_min - t) % Nn
        v1= v[(j + 1) % Nn]
        k= 0.5*(abs(kp[j]) + abs(kp[(j + 1) % Nn]))
        r= min(1.0, v1*v1*k / max(path_alat(P, v1, fn[j]), 1e-6))
        a= min(P['path_b0'] + P['path_b2']*v1*v1, P['path_bmax'])
        a*= max(PATH_ELLIPSE_MIN, 1.0 - e + e*math.sqrt(1.0 - r*r))
        if bf is not None:
            a*= bf[j]                       # spec 0049
        vb= math.sqrt(v1*v1 + 2.0*max(0.0, a)*ds[j])
        if vb < v[j]:
            v[j]= vb
    if P['path_acc0'] > 0:
        for t in range(Nn - 1):
            if t % PATH_CHUNK == PATH_CHUNK - 1:
                yield
            j= (i_min + t) % Nn
            v0= v[j]
            k= 0.5*(abs(kp[j]) + abs(kp[(j + 1) % Nn]))
            r= min(1.0, v0*v0*k / max(path_alat(P, v0, fn[j]), 1e-6))
            a= min(P['path_acc0'], P['path_power'] / max(v0, 1.0)) - PATH_DRAG*v0*v0
            a*= max(PATH_ELLIPSE_MIN, 1.0 - e + e*math.sqrt(1.0 - r*r))
            va= math.sqrt(max(0.0, v0*v0 + 2.0*a*ds[j]))
            if va < v[(j + 1) % Nn]:
                v[(j + 1) % Nn]= va

def path_plan_gen(ks, N, binw, L, last, width, P, f_of, tune=None):
    '''Spec 0027 (generator: yields about every PATH_WORK_STEP units of work, so
    one step never carries the whole plan): line and speed profile from the map.
    ks = centre-line curvature per bin (1/m), N bins of binw m (the last one
    `last` m), L = track length, width = track width estimate (m), f_of = learned
    grip factor per bin (spec 0026). Returns (v per bin (m/s), bind per bin,
    line per bin (trackPos units), geometry G for path_steer()) or None.
    Spec 0049: tune = (braking factor per bin, change of path_margin per bin (m), grip factors in f_of that come
    from the corrections per bin) or None; with it G['alt'] = (v per bin, v per node, grip factor per node) without the
    corrections that make the car faster, on the same line (map_tune_q).
    1. Centre line: heading and position integrated over the bins (heading at the
       start line 0, the map's own frame). The heading change over the lap must
       be within PATH_CLOSE_MAX of k*2*pi; the rest is spread over the bins in
       proportion to |kappa|, the position gap at the end linearly over s.
    2. Nodes every m bins (m*binw ~ PATH_NODE_M; a last segment shorter than half
       of that is merged); line = path_line() within +-(width/2 - path_margin).
    3. Path curvature kp at a node = circle through it and its neighbours;
       v_lim = path_vlim(kp, f), clipped to v_max ('bind' = below v_max).
    4. Backward pass from the slowest node: v_j = min(v_j, sqrt(v_(j+1)^2 +
       2*b*ds)), b = min(path_b0 + path_b2*v_(j+1)^2, path_bmax) times
       max(PATH_ELLIPSE_MIN, 1 - e + e*sqrt(1 - r^2)), r = v_(j+1)^2*|kp| /
       path_alat() on the segment (friction ellipse, e = path_ellipse), ds = path length.
    5. path_acc0 > 0: forward pass with a = min(path_acc0, path_power / v) -
       PATH_DRAG*v^2 (same ellipse factor).
    6. Per bin: linear between the nodes.'''
    m= max(1, int(round(PATH_NODE_M / binw)))
    h= m*binw
    Nn= int(math.ceil(N / m))
    if L - (Nn - 1)*h < 0.5*h:
        Nn-= 1
    if Nn < 2*PATH_MIN_NODES:
        return None
    lens= [binw]*N
    lens[N - 1]= last
    tot= 0.0
    sab= 0.0
    for b in range(N):
        tot+= ks[b]*lens[b]
        sab+= abs(ks[b])*lens[b]
    err= 2*math.pi*round(tot / (2*math.pi)) - tot
    if sab <= 0.0 or abs(err) > PATH_CLOSE_MAX:
        return None
    corr= err / sab
    x= y= th= 0.0
    xs, ys, ths= [0.0], [0.0], [0.0]
    for b in range(N):
        if b % PATH_CHUNK == PATH_CHUNK - 1:
            yield
        d= (ks[b] + corr*abs(ks[b]))*lens[b]
        tm= th + 0.5*d
        x+= lens[b]*math.cos(tm)
        y+= lens[b]*math.sin(tm)
        th+= d
        xs.append(x)
        ys.append(y)
        ths.append(th)
    yield
    cx, cy, cth, nx, ny= [], [], [], [], []
    for j in range(Nn):
        b= j*m
        u= b*binw / L
        cx.append(xs[b] - x*u)
        cy.append(ys[b] - y*u)
        cth.append(ths[b])
        nx.append(-math.sin(ths[b]))
        ny.append(math.cos(ths[b]))
    hw= 0.5*width
    yield
    if tune is None:
        nmax= [max(0.0, hw - P['path_margin'])]*Nn
    else:
        nmax= [max(0.0, hw - P['path_margin'] - tune[1][min(N - 1, j*m)]) for j in range(Nn)]
    lane= yield from path_line_gen(cx, cy, nx, ny, nmax)
    yield
    px= [cx[j] + lane[j]*nx[j] for j in range(Nn)]
    py= [cy[j] + lane[j]*ny[j] for j in range(Nn)]
    kp, ds= [0.0]*Nn, [0.0]*Nn
    fn= [f_of.get(min(N - 1, j*m), 1.0) for j in range(Nn)]
    vmax= P['v_max'] / 3.6
    v= [0.0]*Nn
    bn= [False]*Nn
    for j in range(Nn):
        if j % PATH_CHUNK == PATH_CHUNK - 1:
            yield
        j1= (j + 1) % Nn
        kp[j]= path_menger(px[j - 1], py[j - 1], px[j], py[j], px[j1], py[j1])
        ds[j]= math.hypot(px[j1] - px[j], py[j1] - py[j])
        vl= path_vlim(P, kp[j], fn[j])
        if vl < vmax:
            v[j]= vl
            bn[j]= True
        else:
            v[j]= vmax
    yield from path_brake_gen(P, kp, ds, fn, v, None if tune is None else [tune[0][min(N - 1, j*m)] for j in range(Nn)])
    G= {'len': L, 'h': h, 'nn': Nn, 'w': width, 'cx': cx, 'cy': cy, 'th': cth,
        'lane': lane, 'kp': kp, 'v': v, 'f': fn}   # 'f': grip factor per node (spec 0043)
    vb_, bb_, lb_= [0.0]*N, [False]*N, [0.0]*N
    for b in range(N):
        if b % PATH_CHUNK == 0:
            yield
        j, t, _= path_at(G, b*binw + 0.5*(binw if b < N - 1 else last))
        j1= (j + 1) % Nn
        vb_[b]= v[j] + t*(v[j1] - v[j])
        bb_[b]= bn[j] if t < 0.5 else bn[j1]
        lb_[b]= (lane[j] + t*(lane[j1] - lane[j])) / hw
    if tune is not None and P['map_tune_q'] > 0.5:
        # Spec 0049: the speeds for a shifted line.
        yield
        fa= [min(fn[j], fn[j] / tune[2][min(N - 1, j*m)]) for j in range(Nn)]
        va= []
        for j in range(Nn):
            if j % PATH_CHUNK == PATH_CHUNK - 1:
                yield
            va.append(min(vmax, path_vlim(P, kp[j], fa[j])))
        yield from path_brake_gen(P, kp, ds, fa, va, [min(1.0, tune[0][min(N - 1, j*m)]) for j in range(Nn)])
        vab= []
        for b in range(N):
            if b % PATH_CHUNK == 0:
                yield
            j, t, _= path_at(G, b*binw + 0.5*(binw if b < N - 1 else last))
            vab.append(va[j] + t*(va[(j + 1) % Nn] - va[j]))
        G['alt']= (vab, va, fa)
    return vb_, bb_, lb_, G

def path_at(G, s):
    '''Spec 0027: node j, fraction t (0..1) and length of the node segment that
    contains centre-line distance s (m, folded over the lap).'''
    s%= G['len']
    j= min(G['nn'] - 1, int(s // G['h']))
    seg= G['h'] if j < G['nn'] - 1 else G['len'] - j*G['h']
    return j, (s - j*G['h']) / seg, seg

def path_pose(G, s):
    '''Spec 0027: centre-line point (x, y), heading th, line lane n (m) and
    d lane / ds at distance s. Inside a node segment the heading changes
    linearly (constant curvature): position by the mid-heading.'''
    j, t, seg= path_at(G, s)
    j1= (j + 1) % G['nn']
    th0= G['th'][j]
    dth= (G['th'][j1] - th0 + math.pi) % (2*math.pi) - math.pi
    u= t*seg
    tm= th0 + 0.5*dth*t
    ln= G['lane']
    return (G['cx'][j] + u*math.cos(tm), G['cy'][j] + u*math.sin(tm), th0 + dth*t,
            ln[j] + t*(ln[j1] - ln[j]), (ln[j1] - ln[j]) / seg)

def path_pursuit(rx, ry, phi, tx, ty):
    '''Pure-pursuit curvature (1/m, > 0 = left): the circle through the
    reference point (rx, ry) tangent to heading phi and through the target.'''
    dx, dy= tx - rx, ty - ry
    d2= dx*dx + dy*dy
    if d2 < 1e-6:
        return 0.0
    return 2.0*(-math.sin(phi)*dx + math.cos(phi)*dy) / d2

def path_steer(P, G, ps, dfs, tpos, angle, speed, adj=None):
    '''Spec 0027: (raw steer before the -1..1 clip, planned path curvature at
    the car) that follows the planned line, or None (-> reactive steering)
    below PATH_MIN_SPEED. ps = state {'G': line followed last step or None,
    'o': line offset, m}. The commanded line is lane(s) + o: when following
    starts o = y - lane (the line starts at the car), when a new plan replaces
    the old one o keeps the commanded line continuous, and if the car is farther
    than path_err_max from the commanded line the excess goes into o (no hard
    pull back). o fades as exp(-distance / path_blend); the target point gets
    o*exp(-Ld / path_blend).
    Frame of the map (path_plan()): the centre
    line at s = distFromStart has the point C(s) and heading th(s); the car's CG
    is C + y*(-sin th, cos th), y = trackPos*width/2 (> 0 = left), heading
    phi = th - angle (angle = track direction - car yaw).
    Target T = line point at s + Ld, Ld = path_ld0 + path_ldt*v (m, v in m/s).
    Pure pursuit from the rear axle (PATH_REAR behind the CG): k_pp = 2*y_T / |T - rear|^2
    (y_T = T lateral in the car frame). Feed-forward: k = k_pp + path_ff*(kp(s +
    v*path_ff_t) - k_ref), k_ref = the same pursuit from the line itself at s
    (on the line k = the planned curvature, no corner cutting; off it the
    pursuit difference pulls back). Wheel angle delta = atan(PATH_WHEELBASE*k) +
    path_us*v^2*k; steer = delta / PATH_STEER_LOCK. Spec 0033: path_ld_k shortens
    Ld in corners, path_ub_rate learns a correction ub of the understeer terms
    (ps['ub'], delta -= ub*v^2*kp). Spec 0041: adj (opp_step(), None = none) shifts / bounds
    the commanded line at the car and at the target point (opp_line()).'''
    if speed < PATH_MIN_SPEED:
        ps['G']= None
        return None
    hw= 0.5*G['w']
    cx0, cy0, th0, n0, dn0= path_pose(G, dfs)
    y= tpos*hw
    if ps['G'] is not G:
        if ps['G'] is not None:     # new plan: the commanded line stays where it was
            ps['o']+= path_pose(ps['G'], dfs)[3] - n0
        else:                       # start: the commanded line starts at the car
            ps['o']= y - n0
        ps['G']= G
    blend= max(1.0, P['path_blend'])
    v= speed / 3.6
    o= ps['o']
    e= y - n0 - o
    lim= max(0.0, P['path_err_max'])
    if abs(e) > lim:
        o+= e - math.copysign(lim, e)
    o*= math.exp(-v*LINE_STEP_S / blend)
    ps['o']= o
    n0+= o
    dk= 0.0                     # spec 0046: curvature added by the shift
    if adj is not None:
        n_pl= n0
        n0= opp_line(adj, n0)   # spec 0041: overtaking offset / car alongside
        if adj[5] is not None and P['opp_sh_trk'] > 0.5:
            # Spec 0046: the slope and the curvature of the line really commanded. The heading feedback and
            # the feed-forward knew only those of the planned line: where the shift changed along the
            # track (cut at the edge, moving q) the car followed the planned line's direction, 1-3 m off.
            def shift(d):
                n= path_pose(G, dfs + d)[3] + o*math.exp(-d / blend)
                return opp_line(adj, n, d) - n
            c= OPP_SH_CHORD
            dn0+= (shift(0.5*c) - shift(-0.5*c)) / c
            s= v*max(0.0, P['path_ff_t'])
            sm= shift(s)
            kps= G['kp'][path_at(G, dfs + s)[0]]
            dk= ((shift(s + c) - 2.0*sm + shift(s - c)) / (c*c)
                 + kps*(1.0 / max(0.5, 1.0 - kps*sm) - 1.0))     # radius R -> R - shift
    dn0-= o / blend
    sn, cs= math.sin(th0), math.cos(th0)
    phi= th0 - angle
    ld= max(1.0, P['path_ld0'] + P['path_ldt']*v)
    if P['path_ld_k'] > 0:
        # Spec 0033: shorter look-ahead in and before corners (stronger pull-back to the line).
        h, kpn= G['h'], G['kp']
        j0= int((dfs % G['len']) // h)
        km= 0.0
        for i in range(int(ld // h) + 2):
            km= max(km, abs(kpn[(j0 + i) % G['nn']]))
        ld= max(min(ld, PATH_LD_MIN), ld / (1.0 + P['path_ld_k']*km))
    cx1, cy1, th1, n1, _= path_pose(G, dfs + ld)
    n1+= o*math.exp(-ld / blend)
    if adj is not None:
        n1= opp_line(adj, n1, ld)
    tx, ty= cx1 - n1*math.sin(th1), cy1 + n1*math.cos(th1)
    k= path_pursuit(cx0 - y*sn - PATH_REAR*math.cos(phi), cy0 + y*cs - PATH_REAR*math.sin(phi),
                    phi, tx, ty)
    kp= G['kp']
    nn= G['nn']
    ff= P['path_ff']
    if ff != 0.0:
        php= th0 + math.atan(dn0)
        k_ref= path_pursuit(cx0 - n0*sn - PATH_REAR*math.cos(php), cy0 + n0*cs - PATH_REAR*math.sin(php),
                            php, tx, ty)
        j, t, _= path_at(G, dfs + v*max(0.0, P['path_ff_t']))
        k+= ff*(kp[j] + t*(kp[(j + 1) % nn] - kp[j]) - k_ref)
        if dk != 0.0:
            k+= ff*dk           # spec 0046
    delta= math.atan(PATH_WHEELBASE*k) + P['path_us']*v*v*k
    if P['path_slip'] != 0.0:
        # Tyre slip angle grows with the share of the lateral grip used (about the
        # same angle at the limit at any speed): + path_slip * v^2*k / a(v), |share| <= 1.5.
        delta+= P['path_slip']*clip(v*v*k / max(path_alat(P, v, 1.0), 1e-6), -1.5, 1.5)
    j, t, _= path_at(G, dfs)
    # Lateral error to the commanded line (m, > 0 = car left of it), heading error
    # (rad, > 0 = car points left of it): --log diagnostics and spec 0029 feedback.
    he= (phi - th0 - math.atan(dn0) + math.pi) % (2*math.pi) - math.pi
    if P['path_fb_e'] != 0.0:
        # Spec 0029: Stanley-like pull back to the line (car left of it -> steer right).
        delta-= math.atan(P['path_fb_e']*(y - n0) / (v + PATH_FB_V0))
    if P['path_fb_h'] != 0.0:
        delta-= P['path_fb_h']*he
    kc= kp[j] + t*(kp[(j + 1) % nn] - kp[j])
    if P['path_ub_rate'] > 0:
        # Spec 0033: learn the excess of the understeer terms from the error to the inside
        # of planned corners (car inside -> ub grows -> less wheel), kept over laps.
        ub= ps.get('ub', 0.0)
        if abs(kc) >= PATH_IN_KMIN:
            e_in= clip((y - n0)*math.copysign(1.0, kc), -PATH_UB_EMAX, PATH_UB_EMAX)
            w= min(PATH_UB_WMAX, v*v*abs(kc) / PATH_UB_AREF)
            ub= clip(ub + P['path_ub_rate']*LINE_STEP_S*e_in*w, -P['path_ub_max'], P['path_ub_max'])
            ps['ub']= ub
        delta-= ub*v*v*kc
    if P['path_steer_max'] > 0:
        # Spec 0029: past the tyre's peak slip angle more lock only loses grip (TORCS logs:
        # 18 deg of wheel for a curve that needs 3, car pushed 6 m wide) -> keep the wheel
        # within path_steer_max of the angle of the planned curvature here.
        d0= math.atan(PATH_WHEELBASE*kc) + P['path_us']*v*v*kc
        delta= clip(delta, d0 - P['path_steer_max'], d0 + P['path_steer_max'])
    # --log: command line (trackPos), lateral error, heading error, look-ahead (m).
    ps['diag']= (n0 / hw, y - n0, he, ld)
    return delta / PATH_STEER_LOCK, kc

def map_interp(plan, arr, s):
    '''Value of per-bin list `arr` at distFromStart s (m), linear between bin
    centres, circular over the track length.'''
    N, binw, L= plan['n'], plan['binw'], plan['len']
    s%= L
    b= min(N - 1, int(s // binw))
    c= b*binw + (0.5*binw if b < N - 1 else 0.5*plan['last'])
    if s >= c:
        b0, b1= b, (b + 1) % N
        t= (s - c) / plan['dist'][b0]
    else:
        b0, b1= (b - 1) % N, b
        t= 1.0 - (c - s) / plan['dist'][b0]
    return arr[b0] + t*(arr[b1] - arr[b0])

def map_observe(st, P, S, reversing):
    '''Spec 0026: map bookkeeping of one step (state in st['map']).
    1. Lap line (distFromStart drops by more than half, as learn_observe()):
       track length = max distFromStart seen; grip factors are updated from the
       finished lap (bins within map_learn_win of an event: f *= 1 - map_learn_down;
       bins limited by their own curvature, passed at >= MAP_AT_LIMIT of the plan
       without an event: f *= 1 + map_learn_up; f stays in MAP_F_MIN..MAP_F_MAX);
       then a new plan (map_plan()).
    2. While a plan exists (and not reversing): the highest speedX / v_plan per
       bin, and events (damage grew, |trackPos| > map_edge_pos, |beta| >
       map_slip_beta) at speedX >= MAP_BAD_RATIO * v_plan flag the bins within
       map_learn_win (a set: one lowering per bin and lap); spec 0044: not in a
       contact step / window of contact_observe(), nor while an event begun there lasts.
    3. Mapping (map_add()) on track, not reversing, speedX > MAP_MIN_SPEED,
       |angle| < MAP_MAX_ANGLE; with a plan and the live check on, this step's
       samples are kept in M['live'] (empty list otherwise) for map_live_speed().
    4. Spec 0030, map_db > 0.5: track recognition / fit check (mapdb_observe());
       the plan at a line crossing is made from mapdb_source(), and a plan from the
       database stands in when the own map gives none.'''
    M= st.get('map')
    if M is None:
        M= st['map']= {'acc': {}, 'track_len': 0.0, 'dfs_max': 0.0, 'dfs_prev': None,
                       'plan': None, 'f': {}, 'bad': set(), 'ratio': {}, 'dmg_prev': None,
                       'live': []}
    M['live']= []
    db_on= P['map_db'] > 0.5     # spec 0030: track map database
    lap_len= None                # spec 0030: largest distFromStart before a line crossing this step
    dfs= S.get('distFromStart', 0.0)
    prev= M['dfs_prev']
    if prev is not None and prev > LEARN_WRAP_MIN_DIST and prev - dfs > 0.5*prev:
        lap_len= M['dfs_max']
        M['track_len']= max(M['track_len'], M['dfs_max'])
        M['dfs_max']= 0.0
        plan= M['plan']
        if plan is not None:
            f= M['f']
            for b in M['bad']:
                f[b]= max(MAP_F_MIN, f.get(b, 1.0)*(1.0 - P['map_learn_down']))
            up= P['map_learn_up']
            f_max= MAP_F_MAX
            if tune_on(st, P):
                # Spec 0049: the prepared plan is at the limit already, only what errors took comes back.
                if P['map_tune_up'] <= 0:
                    f_max= 1.0
                else:
                    up*= P['map_tune_up']
            if up > 0:
                nb= len(plan['bind'])   # spec 0030: a plan of another source may have one bin less
                for b, ratio in M['ratio'].items():
                    if b < nb and b not in M['bad'] and plan['bind'][b] and ratio >= MAP_AT_LIMIT:
                        f[b]= min(f_max, f.get(b, 1.0)*(1.0 + up))
        M['bad']= set()
        M['ratio']= {}
        src= mapdb_source(st, P, M) if db_on else M   # spec 0030: own map or the database map
        M['job_db']= src is not M
        if src is M and P['own_grip'] != 1.0 and (P['own_grip_n'] <= 0 or M.get('own_n', 0) < P['own_grip_n']):
            M['own_n']= M.get('own_n', 0) + 1
            src= own_map(M, P)          # spec 0052
        if P['own_vert'] > 0.5:
            M['vert']= own_vert_caps(M, P)      # spec 0052
        if P['path_on'] > 0.5:
            # Spec 0027: the new plan (with the line) is computed a piece per step
            # (map_plan_job()); the old plan stays in use until it is ready.
            M['job']= map_plan_job(src, P, st.get('track_width', TRACK_WIDTH_DEFAULT))
            M['job_new']= True  # its first piece runs next step (this one updated the factors)
        else:
            M['plan']= map_plan(src, P)
            if M['plan'] is not None and M['job_db']:
                M['plan']['db']= True
    if M.get('job_new'):
        M['job_new']= False
    elif M.get('job') is not None:
        try:
            next(M['job'])
        except StopIteration as done:
            M['job']= None
            M['plan']= done.value
            if db_on:
                # Spec 0030: mark a database plan; no own plan (map not covered) -> keep the
                # database plan if the track is recognised and still fits.
                D= st.get('mapdb')
                if M['plan'] is not None and M.get('job_db'):
                    M['plan']['db']= True
                elif M['plan'] is None and D is not None and D['state'] == 'on':
                    M['plan']= D['plan']
    M['dfs_max']= max(M['dfs_max'], dfs)
    M['dfs_prev']= dfs
    speed= S['speedX']
    tpos= S['trackPos']
    angle= S['angle']
    dmg= S.get('damage', 0.0)
    dmg_up= M['dmg_prev'] is not None and dmg > M['dmg_prev']
    M['dmg_prev']= dmg
    plan= M['plan']
    if plan is not None and not reversing:
        N, binw= plan['n'], plan['binw']
        b= min(N - 1, int((dfs % plan['len']) // binw))
        vp= plan['v'][b]
        r= speed / vp if vp > 0 else 0.0
        if r > M['ratio'].get(b, -1.0):
            M['ratio'][b]= r
        bad= dmg_up or abs(tpos) > P['map_edge_pos']
        if not bad:
            beta= slip_angle_deg(speed, S.get('speedY', 0.0))
            bad= beta is not None and abs(beta) > P['map_slip_beta']
        if 'contact' in st:
            # Spec 0044: no event from a contact (or right after one); an event that started
            # then stays ignored until it ends.
            sup= bad and (st['contact']['skip'] or M.get('sup', False)
                          or (P['learn_rival'] > 0.5 and st.get('rival', 0) > 0))   # spec 0047
            M['sup']= sup
            if sup:
                bad= False
        if bad and P['map_learn_down'] > 0 and r >= MAP_BAD_RATIO:
            k= int(math.ceil(max(0.0, P['map_learn_win']) / binw))
            for j in range(-k, k + 1):
                M['bad'].add((b + j) % N)
    samples= None
    if (not reversing and speed > MAP_MIN_SPEED and abs(tpos) < 1.0
            and abs(angle) < MAP_MAX_ANGLE):
        live= M['live'] if plan is not None and P['map_live_tol'] < MAP_LIVE_OFF else None
        if db_on and live is None and st.get('mapdb', {}).get('state') != 'off':
            samples= []         # spec 0030: the samples are needed for the recognition / fit check
        map_add(M, max(1.0, P['map_bin']), dfs, S['track'], angle, tpos,
                st.get('track_width', TRACK_WIDTH_DEFAULT), live if live is not None else samples)
        if live is not None:
            samples= live
        if P['own_vert'] > 0.5:
            # Spec 0052: road slope seen by the car (own vertical profile).
            x= M.setdefault('vz', {}).setdefault(int(dfs // max(1.0, P['map_bin'])), [0, 0.0])
            x[0]+= 1
            x[1]+= S.get('speedZ', 0.0) / speed
    if db_on:
        mapdb_observe(st, P, M, S, samples, lap_len)

def map_live_speed(st, P, plan, dfs):
    '''Spec 0026: live cross-check of the plan (laps 2+). Each curvature sample
    of this step (map_add(): mean kappa over [a, b] m ahead of the car) is
    compared with the plan's curvature k (keff, the max over the bins it
    covers); if |kappa| > (1 + map_live_tol)*k, |kappa| >= MAP_LIVE_KMIN and
    b - a >= MAP_LIVE_SPAN_MIN, the
    visible corner is tighter than the map says, and the car must be able to
    brake from here to v_lim(|kappa|) (map_plan() step 2, grip factor of the
    bin at a) within a metres: sqrt(braking_speed(v_lim, a)). Returns the
    lowest such speed (km/h) or None (no sample tighter than the plan).'''
    M= st.get('map')
    if M is None or not M['live']:
        return None
    N, binw, L= plan['n'], plan['binw'], plan['len']
    keff= plan['keff']
    tol= 1.0 + max(0.0, P['map_live_tol'])
    v_ref= P['decel_ref_speed'] / 3.6
    best= None
    for a, b, kappa in M['live']:
        k= abs(kappa)
        if k < MAP_LIVE_KMIN or b - a < MAP_LIVE_SPAN_MIN:
            continue
        i0= min(N - 1, int(((dfs + a) % L) // binw))
        n= (min(N - 1, int(((dfs + b) % L) // binw)) - i0) % N
        if k <= tol*max(keff[(i0 + j) % N] for j in range(n + 1)):
            continue
        f= M['f'].get(i0, 1.0)
        if plan['path'] is not None:
            vl= path_vlim(P, k, f)      # spec 0027: the grip model of the planned line
        else:
            vl= math.sqrt(max(0.0, f*P['map_mu']) / max(k - f*P['map_aero'], MAP_KAPPA_EPS))
        v2= braking_speed(vl, a, P['decel'], P['decel_low'], v_ref)
        if best is None or v2 < best:
            best= v2
    if best is None:
        return None
    return math.sqrt(max(0.0, best)) * 3.6

def map_valid(st, S):
    '''Spec 0026: the plan to use this step, or None (no plan yet, off track,
    badly turned -> reactive driving).'''
    M= st.get('map')
    if M is None or M['plan'] is None:
        return None
    if abs(S['trackPos']) > 1.0 or abs(S['angle']) > MAP_MAX_ANGLE:
        return None
    return M['plan']

def off_soft_plan(st, P, S):
    '''Spec 0047: the plan to keep following although the car is beside the track, or None (the old way: reactive
    steering, offtrack_speed). Needs a planned line and a harmless case: at most off_dist m beyond the edge,
    |angle| <= off_angle, |slip angle| <= off_beta, speed above SLIP_MIN_SPEED; off_soft 1: only in the rival
    window (rival_observe()).'''
    M= st.get('map')
    if P['off_soft'] <= 0 or M is None or M['plan'] is None or M['plan']['path'] is None:
        return None
    if P['off_soft'] < 1.5 and st.get('rival', 0) <= 0 and st.get('near', 0) <= 0:
        return None
    plan= M['plan']
    if S['speedX'] < SLIP_MIN_SPEED or abs(S['angle']) > P['off_angle'] or \
            (abs(S['trackPos']) - 1.0)*0.5*plan['path']['w'] > P['off_dist']:
        return None
    beta= slip_angle_deg(S['speedX'], S.get('speedY', 0.0))
    if beta is not None and abs(beta) > P['off_beta']:
        return None
    return plan

def map_line_pos(st, P, plan, dfs):
    '''Spec 0026: lateral position from the planned line at dfs + map_lead,
    clamped and rate-limited exactly like racing_line() (shares st['line']).
    None if the plan has no line.'''
    if plan['line'] is None:
        return None
    L= st.get('line')
    if L is None:
        L= st['line']= {'pos': 0.0, 'turn': 0, 'exit_left': 0.0}
    target= map_interp(plan, plan['line'], dfs + P['map_lead'])
    lim= max(0.0, min(P['line_max'], P['edge_pos'] - LINE_EDGE_MARGIN))
    target= clip(target, -lim, lim)
    rate= max(0.0, P['line_rate'])
    L['pos']+= clip(target - L['pos'], -rate, rate)
    return L['pos']

def mapdb_load(path=None):
    '''Spec 0030: read the track map database (default MAPDB_FILE, next to this
    module) into the module global MAPDB and return it as {name: {'len': lap length m,
    'width': m, 'turn': heading change over a lap (rad), 's': piece starts (m), 'h':
    heading at the piece starts (rad, 0 at the start line), 'ha': sum of |heading
    change| up to the piece starts (rad), 'k': piece curvature (1/m)}}; spec 0032:
    'zs' / 'zz' = points of the centre-line elevation profile (m; if the file has them).
    A missing or unreadable file gives {} (the driver then works as without it).'''
    global MAPDB
    db= {}
    try:
        with open(path or MAPDB_FILE, encoding='utf-8') as f:
            data= json.load(f)
        for name, t in data['tracks'].items():
            s, h, ha, k= [], [], [], []
            a= th= tha= 0.0
            for l, kap in t['segs']:
                s.append(a)
                h.append(th)
                ha.append(tha)
                k.append(float(kap))
                a+= float(l)
                th+= float(l)*float(kap)
                tha+= float(l)*abs(float(kap))
            L= float(t['len'])
            if L > 0 and s:
                db[name]= {'len': L, 'width': float(t['width']), 'turn': th, 's': s, 'h': h, 'ha': ha,
                           'k': k}
                # Spec 0032: vertical profile [[s, z], ...] (optional; older files have none).
                zp= t.get('z')
                if zp and len(zp) >= 2:
                    db[name]['zs']= [float(p[0]) for p in zp]
                    db[name]['zz']= [float(p[1]) for p in zp]
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        db= {}
    MAPDB= db
    return db

def mapdb_heading(t, s):
    '''Spec 0030: centre-line heading (rad) of database track t at distance s (m,
    any s >= 0: every whole lap adds t['turn'], so differences never wrap).'''
    L= t['len']
    q= math.floor(s / L)
    r= s - q*L
    i= max(0, bisect.bisect_right(t['s'], r) - 1)
    return q*t['turn'] + t['h'][i] + t['k'][i]*(r - t['s'][i])

def mapdb_turned(t, s):
    '''Spec 0030: sum of |heading change| (rad) of track t from the start line to s
    (0 <= s <= length): how much of the track's shape the samples could have seen.'''
    r= clip(s, 0.0, t['len'])
    i= max(0, bisect.bisect_right(t['s'], r) - 1)
    return t['ha'][i] + abs(t['k'][i])*(r - t['s'][i])

def mapdb_z(t, s):
    '''Spec 0032: centre-line elevation (m) of database track t at distance s (m,
    folded over the lap), linear between the profile points (as the TORCS surface).'''
    zs, zz= t['zs'], t['zz']
    r= s % t['len']
    i= min(len(zs) - 2, max(0, bisect.bisect_right(zs, r) - 1))
    span= zs[i + 1] - zs[i]
    return zz[i] + ((r - zs[i]) / span*(zz[i + 1] - zz[i]) if span > 0 else 0.0)

def mapdb_vert_k(t, s, w):
    '''Spec 0032: vertical curvature (1/m, > 0 = sag / dip, < 0 = crest) of track t at
    s: second difference of the elevation over +-w m (w >= 0.5).'''
    w= max(0.5, w)
    return (mapdb_z(t, s + w) - 2.0*mapdb_z(t, s) + mapdb_z(t, s - w)) / (w*w)

def map_vert_speed(st, P, dfs):
    '''Spec 0032: highest speed (km/h) that respects the vertical speed caps of the
    recognised track (D['vert'] from mapdb_plan_job(): bin starts and caps) within
    MAP_VERT_AHEAD m ahead, with the braking model of the learned caps
    (braking_speed()), reached map_vert_lead m before the capped bin (the braking is
    over before the sag: braking pitch + sag bottom the car out); None if the track is
    not recognised / fitting or has no cap.'''
    D= st.get('mapdb')
    if D is None or D['state'] != 'on' or not D.get('vert'):
        return None
    return vert_cap_speed(D['vert'], P, dfs)

def vert_cap_speed(vert, P, dfs):
    '''Spec 0032 / 0052: the speed of map_vert_speed() for caps vert = (bin starts, caps km/h, bin m, lap m).'''
    vs, vc, binw, L= vert
    s= dfs % L
    n= len(vs)
    i= bisect.bisect_right(vs, s) - 1
    inside= i >= 0 and s - vs[i] < binw    # the car is in capped bin i
    j0= i if inside else i + 1
    v_ref= P['decel_ref_speed'] / 3.6
    lead= max(0.0, P['map_vert_lead'])
    best= None
    for t in range(n):
        j= (j0 + t) % n
        d= 0.0 if (t == 0 and inside) else (vs[j] - s) % L
        if d > MAP_VERT_AHEAD + lead:
            break
        v2= braking_speed(vc[j] / 3.6, max(0.0, d - lead), P['decel'], P['decel_low'], v_ref)
        if best is None or v2 < best:
            best= v2
    if best is None:
        return None
    return math.sqrt(max(0.0, best))*3.6

def mapdb_score(t, dfs, samples):
    '''Spec 0030: (sum of squared errors, count) of this step's curvature samples
    (map_add(): mean kappa over [a, b] m ahead of the car at distFromStart dfs)
    against track t: error = kappa*(b - a) - (heading(dfs + b) - heading(dfs + a)),
    the heading change over the sample (rad), clipped to +-MAPDB_RES_CLIP; samples
    shorter than MAPDB_SPAN_MIN are skipped.'''
    L= t['len']
    sse= 0.0
    n= 0
    for a, b, kappa in samples:
        span= b - a
        if span < MAPDB_SPAN_MIN:
            continue
        sa= (dfs + a) % L
        r= kappa*span - (mapdb_heading(t, sa + span) - mapdb_heading(t, sa))
        if r > MAPDB_RES_CLIP:
            r= MAPDB_RES_CLIP
        elif r < -MAPDB_RES_CLIP:
            r= -MAPDB_RES_CLIP
        sse+= r*r
        n+= 1
    return sse, n

def mapdb_plan_job(D, t, P, M):
    '''Spec 0030 (generator, one next() per step): the map of database track t in
    the form of the driver's own map (map bins of map_bin m, mean curvature of the
    exact centre line, one sample each; grip factors from mapdb_map()),
    PATH_CHUNK bins per step, kept in D['M'], then its plan exactly as on laps 2+
    (map_plan_job() with the track's width, or map_plan() without path_on).
    Spec 0032 (map_vert_a / map_vert_crest > 0 and the track has a profile): the
    vertical speed caps of the bins go to D['vert'] (map_vert_speed()).
    Returns the plan or None.'''
    binw= max(1.0, P['map_bin'])
    L= t['len']
    N= int(math.ceil(L / binw))
    acc= {}
    vert= (P['map_vert_a'] > 0 or P['map_vert_crest'] > 0) and 'zs' in t   # spec 0032
    vs, vc= [], []
    for b in range(N):
        if b % PATH_CHUNK == PATH_CHUNK - 1:
            yield
        a= b*binw
        e= min(L, a + binw)
        if e > a:
            acc[b]= [1.0, (mapdb_heading(t, e) - mapdb_heading(t, a)) / (e - a)]
            if vert:
                # Spec 0032: speed cap of the bin from the vertical curvature at its centre.
                kv= mapdb_vert_k(t, 0.5*(a + e), P['map_vert_w'])
                lim= P['map_vert_a'] if kv > 0 else P['map_vert_crest']
                if lim > 0 and abs(kv) >= MAP_VERT_KMIN:
                    v= math.sqrt(lim / abs(kv))*3.6
                    if v < P['v_max']:
                        vs.append(a)
                        vc.append(v if kv > 0 else -v)
    if vs and P['map_vert_cr_k'] > 0:
        vs, vc= vert_crest_near(vs, vc, [abs(acc[b][1]) if b in acc else 0.0 for b in range(N)], binw,
                                P['map_vert_cr_k'], P['map_vert_cr_d'], P['map_vert_cr_x'])
    vc= [abs(c) for c in vc]
    D['M']= {'acc': acc, 'track_len': L, 'n': N}
    D['vert']= (vs, vc, binw, L) if vs else None
    if P['map_tune'] > 0 and D['track'] in MAPTUNE:     # no entry -> not one step different from spec 0048
        yield
        D['tune']= tune_bins(D['track'], N, binw, L, P, D.get('solo'))     # spec 0049, a step of its own (a few ms)
        yield
    Md= mapdb_map(D, P, M)
    yield
    if P['path_on'] > 0.5:
        plan= yield from map_plan_job(Md, P, t['width'])
    else:
        plan= map_plan(Md, P)
    return plan

def mapdb_map(D, P, M):
    '''Spec 0030: the database map in the form map_plan() takes: its bins, its
    length, and the grip factors of the own map M times map_db_grip (M['f'] itself
    if map_db_grip = 1). Spec 0049: with prepared corrections of the track the grip factors
    are multiplied by them ('tune' = the braking factors and margins for path_plan_gen()).'''
    g= P['map_db_grip']
    f= M['f']
    T= D.get('tune')
    if T is not None:
        f= {b: g*f.get(b, 1.0)*T[0][b] for b in range(D['M']['n'])}
        return {'acc': D['M']['acc'], 'track_len': D['M']['track_len'], 'f': f, 'tune': (T[1], T[2], T[0])}
    if g != 1.0:
        f= {b: g*f.get(b, 1.0) for b in range(D['M']['n'])}
    return {'acc': D['M']['acc'], 'track_len': D['M']['track_len'], 'f': f}

def own_map(M, P):
    '''Spec 0052: the own map M in the form map_plan() takes, its grip factors times own_grip (M['f'] stays as
    learned).'''
    g= P['own_grip']
    n= int(math.ceil(M['track_len'] / max(1.0, P['map_bin']))) if M['track_len'] > 0 else 0
    f= M['f']
    return {'acc': M['acc'], 'track_len': M['track_len'], 'f': {b: g*f.get(b, 1.0) for b in range(n)}}

def vert_crest_near(vs, vc, kb, binw, cr_k, cr_d, cr_x):
    '''Spec 0052: vertical caps vs / vc (vc < 0 = crest) with a crest cap kept only where the track turns
    (|curvature| kb of a bin >= cr_k) within cr_d m of it; elsewhere the crest cap is dropped (cr_x <= 0)
    or allows cr_x times the vertical acceleration (the car may take off over a crest of a straight,
    it must not while it turns).'''
    N= len(kb)
    h= int(math.ceil(max(0.0, cr_d) / binw))
    keep= [c > 0 or max(kb[(int(a // binw) + j) % N] for j in range(-h, h + 1)) >= cr_k for a, c in zip(vs, vc)]
    x= math.sqrt(max(0.0, cr_x))
    return ([a for a, k in zip(vs, keep) if k or x > 0],
            [c if k else c*x for c, k in zip(vc, keep) if k or x > 0])

def own_vert_caps(M, P):
    '''Spec 0052: vertical speed caps (as D['vert'] of map_vert_speed()) from the road slopes of the own map
    (M['vz']: bin -> [samples, sum of speedZ / speedX]); None without a lap length or caps.'''
    L= M['track_len']
    binw= max(1.0, P['map_bin'])
    if L <= 0 or not M.get('vz'):
        return None
    N= int(math.ceil(L / binw))
    acc= [[0, 0.0] for _ in range(N)]
    for key, (n, s) in M['vz'].items():
        b= min(N - 1, int((((key + 0.5)*binw) % L) // binw))
        acc[b][0]+= n
        acc[b][1]+= s
    sl= [s / n if n > 0 else None for n, s in acc]
    h= max(1, int(round(P['own_vert_w'] / binw)))
    vs, vc= [], []
    for b in range(N):
        a, c= sl[(b - h) % N], sl[(b + h) % N]
        if a is None or c is None:
            continue
        kv= (c - a) / (2*h*binw)
        lim= P['own_vert_a'] if kv > 0 else P['own_vert_crest']
        if lim > 0 and abs(kv) >= MAP_VERT_KMIN:
            v= math.sqrt(lim / abs(kv))*3.6
            if v < P['v_max']:
                vs.append(b*binw)
                vc.append(v if kv > 0 else -v)
    if vs and P['own_vert_cr_k'] > 0:
        sw, swk= [0.0]*N, [0.0]*N
        for key, (w, wk) in M['acc'].items():
            b= min(N - 1, int((((key + 0.5)*binw) % L) // binw))
            sw[b]+= w
            swk[b]+= wk
        vs, vc= vert_crest_near(vs, vc, [abs(k / w) if w > 0 else 0.0 for w, k in zip(sw, swk)], binw,
                                P['own_vert_cr_k'], P['map_vert_cr_d'], 0.0)
    vc= [abs(c) for c in vc]
    return (vs, vc, binw, L) if vs else None

def maptune_load(path=None):
    '''Spec 0049: read the prepared track corrections (default MAPTUNE_FILE) into the module global MAPTUNE:
    {name: {'len': lap length (m), 's': points along the lap (m, rising), 'f': grip factor, 'b': braking factor,
    'm': change of path_margin (m) at the points}}. Spec 0050, optional: 'k' = factor of map_tune_k for this track,
    'below' = map_below for this track. Missing / unreadable file or a bad entry -> without it.
    Spec 0059, optional: 'solo' = a second entry (same keys, 'len' of the track) for driving alone; a bad one is left out.'''
    global MAPTUNE
    T= {}
    def entry(t, length):
        e= {k: [float(x) for x in t[k]] for k in ('s', 'f', 'b', 'm')}
        e['len']= length
        e['k']= float(t.get('k', 1.0))
        e['below']= float(t['below']) if 'below' in t else None
        n= len(e['s'])
        if (n > 0 and all(len(e[k]) == n for k in ('f', 'b', 'm')) and 0.0 <= e['s'][0] and e['s'][-1] < e['len']
                and all(a < b for a, b in zip(e['s'], e['s'][1:])) and min(e['f'] + e['b']) > 0
                and all(math.isfinite(x) for k in ('f', 'b', 'm') for x in e[k])
                and math.isfinite(e['k']) and e['k'] > 0 and (e['below'] is None or e['below'] >= 0)):
            return e
        return None
    try:
        with open(path or MAPTUNE_FILE, encoding='utf-8') as fh:
            data= json.load(fh)['tracks']
        for name, t in data.items():
            e= entry(t, float(t['len']))
            if e is not None:
                T[name]= e
                if 'solo' in t:
                    try:
                        e['solo']= entry(t['solo'], e['len'])
                    except (ValueError, KeyError, TypeError, AttributeError):
                        e['solo']= None
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        T= {}
    MAPTUNE= T
    return T

def tune_bins(name, N, binw, L, P, solo=False):
    '''Spec 0049: prepared corrections of track `name` per map bin: (grip factors, braking factors, changes of
    path_margin (m)), linear between the points around the lap, weighted by map_tune (0 = none, 1 = full), the
    grip also times map_tune_k. None if the track has no entry (or one for another lap length).
    Spec 0059: solo -> from its entry 'solo'.'''
    e= (MAPTUNE if MAPTUNE is not None else maptune_load()).get(name)
    if solo and e is not None:
        e= e['solo']
    if e is None or abs(e['len'] - L) > MAPDB_LEN_TOL:
        return None
    w= clip(P['map_tune'], 0.0, 1.0)
    s, n= e['s'], len(e['s'])
    out= [[], [], []]
    for b in range(N):
        x= min(L, (b + 0.5)*binw)
        i= bisect.bisect_right(s, x) - 1    # -1: before the first point, between the last one and it
        j= (i + 1) % n
        span= (s[j] - s[i]) % L or L
        t= ((x - s[i]) % L) / span
        for o, k, one in zip(out, 'fbm', (1.0, 1.0, 0.0)):
            o.append(one + w*(e[k][i] + t*(e[k][j] - e[k][i]) - one))
    k= P['map_tune_k']*e['k']
    out[0]= [x*k for x in out[0]]
    return out

def tune_on(st, P):
    '''Spec 0049: True while the plans come from the database with prepared corrections.'''
    D= st.get('mapdb')
    return P['map_tune'] > 0 and D is not None and D['state'] == 'on' and D.get('tune') is not None

def mapdb_drop(st, P, M, D, why):
    '''Spec 0030: stop using the database (state 'off'). If the plan in use came
    from it, it is removed (reactive driving, as on lap 1 without the database) and
    a plan from the own map is started (None until the own map covers a lap).'''
    D['state']= 'off'
    D['why']= why
    D['job']= None
    if M['plan'] is not None and M['plan'].get('db'):
        M['plan']= None
        width= st.get('track_width', TRACK_WIDTH_DEFAULT)
        if P['path_on'] > 0.5:
            M['job']= map_plan_job(M, P, width)
            M['job_db']= False
        else:
            M['plan']= map_plan(M, P)
    elif M.get('job_db'):
        M['job']= None              # a database plan in the making (map_db > 1.5): not wanted now
        M['job_db']= False

def mapdb_source(st, P, M):
    '''Spec 0030: the map the plan of the next lap is made from: the database map
    (map_db > 1.5 and the track is recognised and still fits) or the own map M.'''
    D= st.get('mapdb')
    if P['map_db'] > 1.5 and D is not None and D['state'] == 'on' and D['M'] is not None:
        return mapdb_map(D, P, M)
    return M

def mapdb_observe(st, P, M, S, samples, lap_len):
    '''Spec 0030: track recognition and fit check of one step (state in
    st['mapdb'], called by map_observe(); samples = this step's map_add() samples,
    lap_len = largest distFromStart before a start-line crossing this step, else None).
    'search': candidates = all database tracks; before the first line crossing a
      track shorter than distFromStart - MAPDB_LEN_TOL is dropped (the car starts
      behind the line: distFromStart = length - grid gap), at each crossing every
      track whose length differs from lap_len by more than MAPDB_LEN_TOL; the
      samples are scored against every candidate (mapdb_score()). After the
      crossing, from map_db_dist m on, with >= MAPDB_MIN_N samples and once the
      best candidate has turned MAPDB_TURN_MIN since the line (mapdb_turned()): it
      is taken if its RMS <= map_db_tol and the second best's RMS >= MAPDB_RATIO
      times it (equal maps, e.g. dirt-4 = eroad, never decide); no candidate left
      or no decision by MAPDB_TURN_GIVEUP turned -> 'off'.
    'build': track found (MAPDB_NO_PLAN categories, longer than MAPDB_LEN_MAX -> 'off'): track width and
      length are set from the database, the plan is made a piece per step
      (mapdb_plan_job(), while the own map has no job running) -> 'on': the plan
      is used now if there is none (lap 1) or map_db > 1.5.
    'build' / 'on': the samples keep being scored against the track over windows of
      MAPDB_WIN m of distRaced; RMS > MAPDB_FAIL_K*map_db_tol -> mapdb_drop().'''
    D= st.get('mapdb')
    if D is None:
        db= MAPDB if MAPDB is not None else mapdb_load()
        D= st['mapdb']= {'state': 'search' if db else 'off', 'cands': {n: [0.0, 0] for n in db},
                         'crossed': False, 'track': None, 'rms': None, 'job': None, 'M': None,
                         'plan': None, 'win': [0.0, 0, 0.0], 'win_max': 0.0,
                         'why': '' if db else 'no database', 'vert': None}
    dfs= S.get('distFromStart', 0.0)
    if D['state'] == 'search':
        C= D['cands']
        if lap_len is not None:
            D['crossed']= True
            for n in list(C):
                if abs(MAPDB[n]['len'] - lap_len) > MAPDB_LEN_TOL:
                    del C[n]
        elif not D['crossed']:
            for n in list(C):
                if dfs > MAPDB[n]['len'] + MAPDB_LEN_TOL:
                    del C[n]
        if samples:
            for n, c in C.items():
                e, k= mapdb_score(MAPDB[n], dfs, samples)
                c[0]+= e
                c[1]+= k
        if not C:
            D['state']= 'off'
            D['why']= 'no track of this length'
        elif D['crossed'] and dfs >= P['map_db_dist']:
            ranked= sorted((math.sqrt(c[0] / c[1]), n) for n, c in C.items() if c[1] >= MAPDB_MIN_N)
            turned= mapdb_turned(MAPDB[ranked[0][1]], dfs) if ranked else 0.0
            if ranked and turned >= MAPDB_TURN_MIN:
                rms, best= ranked[0]
                D['rms']= rms
                if rms <= P['map_db_tol'] and (len(ranked) < 2 or ranked[1][0] >= MAPDB_RATIO*rms):
                    D['track']= best
                    if best.startswith(MAPDB_NO_PLAN):
                        D['state']= 'off'
                        D['why']= 'no plan for this category'
                    elif MAPDB[best]['len'] > MAPDB_LEN_MAX:
                        D['state']= 'off'
                        D['why']= 'track too long to plan in time'
                    else:
                        t= MAPDB[best]
                        D['state']= 'build'
                        st['track_width']= t['width']
                        M['track_len']= t['len']
                        # Spec 0059: once the plan is ready, its entry stays to the end of the run (also at lap lines).
                        D['solo']= st.get('race') == '' and (MAPTUNE or {}).get(best, {}).get('solo') is not None
                        D['job']= mapdb_plan_job(D, t, P, M)
                        D['win']= [0.0, 0, S.get('distRaced', 0.0)]
            if D['state'] == 'search' and turned >= MAPDB_TURN_GIVEUP:
                D['state']= 'off'
                D['why']= 'no clear fit'
    if D['state'] in ('build', 'on'):
        W= D['win']
        if samples:
            e, k= mapdb_score(MAPDB[D['track']], dfs, samples)
            W[0]+= e
            W[1]+= k
        if S.get('distRaced', 0.0) - W[2] >= MAPDB_WIN and W[1] >= MAPDB_MIN_N:
            rms= math.sqrt(W[0] / W[1])
            D['rms']= rms
            D['win_max']= max(D['win_max'], rms)
            D['win']= [0.0, 0, S.get('distRaced', 0.0)]
            if rms > MAPDB_FAIL_K*P['map_db_tol']:
                mapdb_drop(st, P, M, D, 'map does not fit')
    if D['state'] == 'build' and D['solo'] and st.get('race'):
        D['solo']= False            # spec 0059: another car seen while the plan is made: again, with the entry for races
        D['job']= mapdb_plan_job(D, MAPDB[D['track']], P, M)
    if D['state'] == 'build' and M.get('job') is None:
        try:
            next(D['job'])
        except StopIteration as done:
            D['job']= None
            plan= done.value
            if plan is None:
                D['state']= 'off'
                D['why']= 'no plan'
            else:
                plan['db']= True
                D['plan']= plan
                D['state']= 'on'
                if M['plan'] is None or P['map_db'] > 1.5:
                    M['plan']= plan
    # --log: state (-1 off, 0 search, 1 build, 2 on), track, RMS, candidates left.
    st['mapdb_diag']= ({'off': -1, 'search': 0, 'build': 1, 'on': 2}[D['state']],
                       D['track'] or '', D['rms'] if D['rms'] is not None else '', len(D['cands']))

def opp_sensor_cols(S):
    '''Spec 0041, --log: [racePos, opp_min, opp_min_i, opp_front, opp_side, opp_rear] from the
    'opponents' sensor (TelemetryLogger.OPP_COLUMNS).'''
    o= S.get('opponents')
    if type(o) is not list or len(o) != OPP_SECTORS:
        return [S.get('racePos', '')] + [''] * 5
    i= min(range(OPP_SECTORS), key=lambda k: o[k])
    return [S.get('racePos', ''), '%.1f' % o[i], i, '%.1f' % min(o[15:21]),
            '%.1f' % min(o[6:12] + o[24:30]), '%.1f' % min(o[0:3] + o[33:36])]

def opp_shift(n, q, lim):
    '''Spec 0041: commanded lateral position n (m, > 0 = left) shifted by the line offset q; the shift
    does not take it past +-lim (a line already outside stays where it is).'''
    if q == 0.0:
        return n
    return clip(n + q, min(n, -lim), max(n, lim))

def opp_line(adj, n, d=0.0):
    '''Spec 0041: commanded lateral position n (m) with the opponent adjustment adj = (q, lo, hi, lim, hw,
    off) of opp_step(): shifted by q (opp_shift()), then kept within lo..hi (cars alongside). off (spec
    0046) = the offset as a function of the distance ahead d (m), None = the constant q.'''
    q, lo, hi, lim, _, off= adj
    return clip(opp_shift(n, q, lim) if off is None else n + off(d), lo, hi)

class OppOffset():
    '''Spec 0046: the line offset along the track ahead. The planned line plus a constant q, cut at the
    edge limit, has a kink where it meets the limit: the planned line still heads for the edge (a swing
    to the outside before a corner), the car cannot turn away at once and runs off. Here the offset
    shrinks in time: where the line leaves less room than |q| on the side of the offset (room = lim -
    line), |offset| <= room there and grows back to |q| before and after over the distance a smoothstep
    move needs at opp_sh_lat m/s^2 of extra lateral acceleration. off(d) = offset d m ahead (d >=
    -OPP_SH_BACK m) for the offset moving from q toward q_t at `slope` m per m (not through 0).'''
    def __init__(self, P, G, dfs, o_line, blend, lim, q, q_t, slope, v, look):
        self.sd= sd= 1.0 if (q if q != 0.0 else q_t) >= 0 else -1.0
        self.q, self.slope= abs(q), slope
        self.to= max(0.0, q_t*sd)
        L, h, Nn, lane= G['len'], G['h'], G['nn'], G['lane']
        s0= dfs % L
        j0= min(Nn - 1, int(s0 // h))
        nb= int(math.ceil(OPP_SH_BACK / h)) + 1
        n= min(Nn - 1, nb + int(look // h) + 3)
        self.h, self.x0= h, j0*h - s0 - nb*h       # distance of node 0 from the car (m)
        x0= self.x0
        self.room= room= [max(0.0, lim - sd*(lane[(j0 - nb + i) % Nn]
                                             + o_line*math.exp(-max(0.0, x0 + i*h) / blend))) for i in range(n)]
        top= max(self.q, self.to)
        self.env= env= [min(top, r) for r in room]
        k= v*math.sqrt(6.0 / max(0.5, P['opp_sh_lat']))
        # Tightest places first: what they leave already satisfies most of the others.
        for r, i in sorted((r, i) for i, r in enumerate(room) if r < top):
            if r > env[i] + 0.05:
                continue
            m= max(1, int(k*math.sqrt(top - r) / h))
            w= 1.0 / (m + 1)
            for j in range(max(0, i - m), min(n, i + m + 1)):
                u= abs(j - i)*w
                a= r + (top - r)*u*u*(3.0 - 2.0*u)
                if a < env[j]:
                    env[j]= a

    def at(self, arr, d):
        x= clip((d - self.x0) / self.h, 0.0, len(arr) - 1.001)
        i= int(x)
        return arr[i] + (x - i)*(arr[i + 1] - arr[i])

    def __call__(self, d, slope=None):
        sl= (self.slope if slope is None else slope)*max(0.0, d)
        return self.sd*min(self.q + clip(self.to - self.q, -sl, sl), self.at(self.env, d))

def opp_slow_dist(P, plan, dfs, speed, v_react):
    '''Spec 0041: distance (m) to the first slow point ahead within opp_pass_look (planned speed
    below opp_pass_vfrac * speed; without a plan: 0 if the reactive target is), None = none.'''
    lim= P['opp_pass_vfrac']*speed
    if plan is None:
        return 0.0 if v_react < lim else None
    s, look, step= 0.0, P['opp_pass_look'], max(1.0, plan['binw'])
    while s <= look:
        if map_interp(plan, plan['v'], dfs + s) < lim:
            return s
        s+= step
    return None

def opp_ql_scan(P, G, dfs, q, q_t, lim, look, slope, lo=-OPP_INF, hi=OPP_INF, d_side=0.0, off=None):
    '''Spec 0043: the planned line (geometry G of path_plan_gen()) ahead of distFromStart dfs, shifted
    by the line offset as opp_shift(lane, q', lim) with q' = q moving toward q_t by `slope` m per m
    driven, then kept within lo..hi (cars alongside, as opp_line()) up to d_side m ahead. For every node within `look` m ahead: (d, kq, kp, f, dsq, dsl, vp) = centre-line distance
    (m), curvature of the shifted / planned line (1/m, circle through the node and its neighbours,
    as kp of the plan), grip factor, length of the segment to the next node on the shifted / planned
    line (m), planned speed (m/s). Both curvatures over chords of OPP_QL_CHORD m (a kink where the
    shifted line meets the edge limit is driven round, not taken as a corner). off (spec 0046): the
    offset as OppOffset instead of q'.'''
    L, h, Nn= G['len'], G['h'], G['nn']
    cx, cy, th, lane, kp, vp= G['cx'], G['cy'], G['th'], G['lane'], G['kp'], G['v']
    fg= G.get('f')
    span= max(1, int(round(OPP_QL_CHORD / h)))
    s0= dfs % L
    j0= min(Nn - 1, int(s0 // h))

    def pt(j, n):
        return cx[j] - n*math.sin(th[j]), cy[j] + n*math.cos(th[j])

    out= []
    for i in range(1, Nn):
        j= (j0 + i) % Nn
        d= (j*h - s0) % L
        if d > look:
            break
        qq= q + clip(q_t - q, -slope*d, slope*d)
        if d > d_side:
            lo, hi= -OPP_INF, OPP_INF
        jm, jp, j1= (j - span) % Nn, (j + span) % Nn, (j + 1) % Nn
        if off is None:
            ax, ay= pt(jm, clip(opp_shift(lane[jm], qq, lim), lo, hi))
            bx, by= pt(j, clip(opp_shift(lane[j], qq, lim), lo, hi))
            ex, ey= pt(jp, clip(opp_shift(lane[jp], qq, lim), lo, hi))
            fx, fy= pt(j1, clip(opp_shift(lane[j1], qq, lim), lo, hi))
        else:
            ax, ay= pt(jm, clip(lane[jm] + off(d - span*h), lo, hi))
            bx, by= pt(j, clip(lane[j] + off(d), lo, hi))
            ex, ey= pt(jp, clip(lane[jp] + off(d + span*h), lo, hi))
            fx, fy= pt(j1, clip(lane[j1] + off(d + h), lo, hi))
        lx, ly= pt(j, lane[j])
        mx, my= pt(j1, lane[j1])
        if span == 1:
            kpj= kp[j]
        else:
            px, py= pt(jm, lane[jm])
            rx, ry= pt(jp, lane[jp])
            kpj= path_menger(px, py, lx, ly, rx, ry)
        out.append((d, path_menger(ax, ay, bx, by, ex, ey), kpj, 1.0 if fg is None else fg[j],
                    math.hypot(fx - bx, fy - by), math.hypot(mx - lx, my - ly), vp[j]))
    return out

def opp_ql_vq(P, kq, kp, f):
    '''Spec 0043: corner speed (m/s) of a shifted line node, None where it is not tighter than the
    planned line (OPP_QL_KREL).'''
    if abs(kq) <= abs(kp)*(1.0 + OPP_QL_KREL):
        return None
    return path_vlim(P, kq, f*P['opp_ql_grip'])

def opp_ql_brake(P, v):
    '''Spec 0043: the plan's braking deceleration (m/s^2) at speed v (m/s), path_plan_gen() step 4.'''
    return max(1.0, min(P['path_b0'] + P['path_b2']*v*v, P['path_bmax']))

def opp_ql_cap(P, nodes, v):
    '''Spec 0043 (Q): highest speed (km/h) from which the car still brakes (opp_ql_brake(), after a
    reaction distance v*opp_ql_t) to the corner speed of every shifted line node that is tighter than
    the planned line, None = no such node.'''
    react= v*max(0.0, P['opp_ql_t'])
    best= None
    for d, kq, kp, f, _, _, _ in nodes:
        vq= opp_ql_vq(P, kq, kp, f)
        if vq is None:
            continue
        x= vq*vq + 2.0*opp_ql_brake(P, vq)*max(0.0, d - react)
        if best is None or x < best:
            best= x
    return None if best is None else math.sqrt(best)*3.6

def opp_ql_gain(P, nodes, v, vo):
    '''Spec 0043 (P): distance (m) we gain over the window `nodes` on the shifted line against a car
    at speed vo (m/s) now. Our speed per node: the planned speed, the shifted line's corner speed
    with braking toward the next ones (backward pass), at most our speed v now. The other car: the
    planned speed (at most v) times rb = vo / v (OPP_QL_RB_MIN..1) on the planned line. Gain = (its
    time - ours) times our mean speed over the window.'''
    if not nodes:
        return 0.0
    vv= max(v, OPP_QL_VMIN)
    rb= clip(vo / vv, OPP_QL_RB_MIN, 1.0)
    cb= [OPP_INF]*len(nodes)
    nxt= OPP_INF
    for i in range(len(nodes) - 1, -1, -1):
        d, kq, kp, f, dsq, _, _= nodes[i]
        c= OPP_INF
        if nxt < OPP_INF:
            c= math.sqrt(nxt*nxt + 2.0*opp_ql_brake(P, nxt)*dsq)
        vq= opp_ql_vq(P, kq, kp, f)
        if vq is not None:
            c= min(c, vq)
        cb[i]= nxt= c
    tu= tb= du= 0.0
    for i, (d, kq, kp, f, dsq, dsl, vp) in enumerate(nodes):
        u= max(OPP_QL_VMIN, min(vp, cb[i], vv))
        w= max(OPP_QL_VMIN, rb*min(vp, vv))
        tu+= dsq / u
        tb+= dsl / w
        du+= dsq
    return (tb - tu)*du / max(tu, 1e-6)

def opp_nn_forward(P, x):
    '''Spec 0042: the opponent net on the feature list x (OPP_NN_IN floats) with the weights
    P['opp_nn_w...'] (layout: OPP_NN_* constants). Returns OPP_NN_OUT outputs in -1..1 (tanh);
    all weights 0 -> all outputs 0.'''
    w= [P[k] for k in OPP_NN_KEYS]
    h= []
    j= 0
    for _ in range(OPP_NN_HID):
        a= w[j + OPP_NN_IN]
        for i in range(OPP_NN_IN):
            a+= w[j + i]*x[i]
        h.append(math.tanh(a))
        j+= OPP_NN_IN + 1
    out= []
    for _ in range(OPP_NN_OUT):
        a= w[j + OPP_NN_HID]
        for i in range(OPP_NN_HID):
            a+= w[j + i]*h[i]
        out.append(math.tanh(a))
        j+= OPP_NN_HID + 1
    return out

def opp_fr_profile(P, plan, dfs, v):
    '''Spec 0045: speed profile ahead of distFromStart dfs, one value every OPP_FR_STEP m (i = 0: here):
    u = our speed (m/s) from v now, accelerating up to the planned speed; t = time (s) to get there;
    c = expected highest speed of another car (opp_fr_lead_k * planned speed, reached by braking at
    opp_fr_lead_b).'''
    n, h= OPP_FR_N, OPP_FR_STEP
    vp= [map_interp(plan, plan['v'], dfs + i*h) / 3.6 for i in range(n)]
    c= [P['opp_fr_lead_k']*x for x in vp]
    bl= 2.0*max(1.0, P['opp_fr_lead_b'])*h
    for i in range(n - 2, -1, -1):
        c[i]= min(c[i], math.sqrt(c[i + 1]*c[i + 1] + bl))
    u, t= [max(OPP_QL_VMIN, v)], [0.0]
    for i in range(1, n):
        u0= u[-1]
        a= min(OPP_FR_AMAX, OPP_FR_POW / u0) - OPP_FR_DRAG*u0*u0
        u1= max(OPP_QL_VMIN, min(vp[i], math.sqrt(max(0.0, u0*u0 + 2.0*a*h))))
        u.append(u1)
        t.append(t[-1] + 2.0*h / (u0 + u1))
    return {'u': u, 't': t, 'c': c}

def opp_fr_at(arr, d):
    '''Spec 0045: value of a profile list of opp_fr_profile() d m ahead (linear, constant past the ends).'''
    x= clip(d / OPP_FR_STEP, 0.0, OPP_FR_N - 1.0)
    i= min(OPP_FR_N - 2, int(x))
    return arr[i] + (x - i)*(arr[i + 1] - arr[i])

def opp_fr_limit(P, prof, ds, vo, tg):
    '''Spec 0045 (B): highest speed (m/s) now from which we stay behind the car ds m ahead (speed vo, m/s)
    in its expected motion (its speed now, but not above prof['c']), when we brake at opp_fr_b after
    tg s and keep opp_len + opp_gap + opp_fr_tgap*vo (tg = 0, only possibly in our lane: no time gap):
    min over t of (its way + ds - gap + b/2*(t - tg)^2) / t; a gap already too small is opened over 1 s.'''
    b= max(1.0, P['opp_fr_b'])
    g= ds - P['opp_len'] - P['opp_gap'] - (max(0.0, P['opp_fr_tgap'])*vo if tg > 0 else 0.0)
    way, w, best= 0.0, vo, None
    for i in range(1, OPP_FR_NT + 1):
        t= i*OPP_FR_DT
        w= max(w - OPP_FR_LEAD_BMAX*OPP_FR_DT, min(w, opp_fr_at(prof['c'], ds + way)))
        way+= max(0.0, w)*OPP_FR_DT
        if t < 0.5:
            continue
        x= (way + 0.5*b*max(0.0, t - tg)**2) / t + (g / t if g > 0.0 else g / max(t, 1.0))
        if best is None or x < best:
            best= x
    return max(0.0, best)

def opp_sh_room(P, prof, n_line, lim, sd, need, c):
    '''Spec 0046: True if the line leaves room for the offset `need` (m, toward side sd, what clears car c) at
    every place from where we catch it until we are past it. We drive the profile prof; the car is c['rho']
    times as fast and is taken to follow the shape of our line (bots do).'''
    if need <= 0.0:
        return True
    rho= c['rho']
    if rho is None or c['tc'] >= OPP_SH_TC:
        return False
    ts, x0= prof['t'], 0.0
    i= 1
    while i < OPP_FR_N - 1 and ts[i] < c['tc']:
        i+= 1
    x0= OPP_FR_STEP*(i - 1 + clip((c['tc'] - ts[i - 1]) / max(1e-3, ts[i] - ts[i - 1]), 0.0, 5.0))
    x1= x0 + min(OPP_SH_PASS_MAX, 2.0*P['opp_len'] / max(0.02, 1.0 - rho))
    while True:
        if lim - sd*n_line(x0) < need:
            return False
        if x0 >= x1:
            return True
        x0= min(x1, x0 + OPP_FR_STEP)

def opp_at_lead_k(vp, K=None):
    '''Spec 0047: expected speed of a bot / our planned speed vp (m/s) in a corner (OPP_AT_K, linear).'''
    K= K or OPP_AT_K
    if vp <= K[0][0]:
        return K[0][1]
    for (v0, k0), (v1, k1) in zip(K, K[1:]):
        if vp < v1:
            return k0 + (k1 - k0)*(vp - v0) / (v1 - v0)
    return K[-1][1]

def opp_at_profile(P, G, dfs, rec, K=None):
    '''Spec 0047: what both cars can do ahead of distFromStart dfs, one value per node of the planned line G from
    the one at / behind the car on: (d0, h, lane, kp, f, vp, c) = distance of the first node (m, <= 0), spacing, our
    planned line, its curvature, grip factor, planned speed (m/s), expected highest speed of the car ahead (m/s: the
    recorded one of this place, else opp_at_lead_k() * plan reached by braking at OPP_AT_B).'''
    h, Nn= G['h'], G['nn']
    s0= dfs % G['len']
    j0= min(Nn - 1, int(s0 // h))
    n= min(Nn, int(OPP_AT_LOOK // h) + 2)
    J= [(j0 + i) % Nn for i in range(n)]
    vp= [max(OPP_QL_VMIN, G['v'][j]) for j in J]
    c= []
    for j, v in zip(J, vp):
        r= rec.get(int(j*h // OPP_FR_STEP)) if rec else None
        c.append(r if r is not None else opp_at_lead_k(v, K)*v)
    bl= 2.0*OPP_AT_B*h
    for i in range(n - 2, -1, -1):
        c[i]= min(c[i], math.sqrt(c[i + 1]*c[i + 1] + bl))
    fg= G.get('f')
    return (j0*h - s0, h, [G['lane'][j] for j in J], [G['kp'][j] for j in J],
            [1.0]*n if fg is None else [fg[j] for j in J], vp, c)

def opp_at_sim(P, prof, v, ds, vo, q_t, lim, t_move, slow):
    '''Spec 0047: both cars over the next opp_at_t s. We (speed v, m/s) drive the planned line shifted by q_t (within
    +-lim; slower where that is tighter, opp_ql_grip) with our acceleration (OPP_FR_*), but stay behind the car
    until the sideways move is done (t_move s). It starts ds m ahead at vo and drives at most the speeds of
    opp_at_profile(), speeding up by opp_at_lead_a of ours at its speed (slow: it keeps vo). Returns
    (gain, t_pass, t_reach, x0, x1): the largest lead of our tail on its nose minus opp_at_m (m, >= 0 = passed), when (s,
    None = never), when we reach its tail (s, None), our way from then until the pass / the end (m).'''
    d0, h, lane, kp, f, vp, c= prof
    n= len(vp)
    cap= []
    gr= P['opp_ql_grip']
    for i in range(n):
        x= vp[i]
        if kp[i] != 0.0:
            s= opp_shift(lane[i], q_t, lim) - lane[i]
            k= kp[i] / max(0.3, 1.0 - kp[i]*s)
            if abs(k) > abs(kp[i])*(1.0 + OPP_QL_KREL):
                x= min(x, path_vlim(P, k, f[i]*gr))
        cap.append(x)
    for i in range(n - 2, -1, -1):
        if cap[i] > cap[i + 1]:
            cap[i]= min(cap[i], math.sqrt(cap[i + 1]*cap[i + 1] + 2.0*opp_ql_brake(P, cap[i + 1])*h))
    ln, dt, ka= P['opp_len'], OPP_AT_DT, P['opp_at_lead_a']
    xu, xh, vu, vh, t= 0.0, ds, max(1.0, v), max(0.0, vo), 0.0
    best, x0, x1, tr, tp= -OPP_INF, None, 0.0, None, None
    for _ in range(int(P['opp_at_t'] / dt)):
        t+= dt
        a= min(OPP_FR_AMAX, OPP_FR_POW / vu) - OPP_FR_DRAG*vu*vu
        vu= max(1.0, min(vu + a*dt, max(cap[min(n - 1, int((xu - d0) / h))], vu - OPP_FR_LEAD_BMAX*dt)))
        if not slow:
            w= max(5.0, vh)
            a= ka*(min(OPP_FR_AMAX, OPP_FR_POW / w) - OPP_FR_DRAG*w*w)
            vh= max(0.0, min(vh + a*dt, max(c[min(n - 1, int((xh - d0) / h))], vh - OPP_FR_LEAD_BMAX*dt)))
        xu+= vu*dt
        xh+= vh*dt
        g= xu - xh
        if tr is None and g > -ln - P['opp_gap']:
            tr, x0= t, xu
        if t < t_move and g > -ln and ds > ln:
            xu, vu, g= xh - ln, min(vu, max(1.0, vh)), -ln      # still behind it: held up
        g-= ln + P['opp_at_m']
        if g > best:
            best= g
        if tp is None:
            x1= xu
            if g >= 0.0:
                tp= t
    return best, tp, tr, x0, x1

def opp_pl_model(O, P, cars, vp_at):
    '''Spec 0055: what the cars ahead can do, learned while following them (the table OPP_AT_K and opp_at_lead_a hold for
    the slow cars of the built-in bots only): O['ka'] = their acceleration / ours at the same speed, O['K'] = their speed /
    our planned speed there while they are not speeding up, by class of the planned speed (knots of OPP_AT_K).'''
    if 'ka' not in O:
        O['ka'], O['K']= OPP_PL_KA0, [k for _, k in OPP_AT_K]
    for c in cars:
        if c['age'] < OPP_PL_AGE or not P['opp_len'] < c['ds'] < OPP_PL_REC_D or c['vo'] < OPP_PL_VMIN:
            continue
        w= c['vo']
        am= min(OPP_FR_AMAX, OPP_FR_POW / w) - OPP_FR_DRAG*w*w
        if c['acc'] > OPP_PL_ACC and am > 2.0*OPP_PL_ACC:
            O['ka']+= OPP_PL_LEARN*(clip(c['acc'] / am, 0.3, 1.2) - O['ka'])
        elif c['acc'] < 0.5*OPP_PL_ACC:
            x= vp_at(c['ds'])
            i= min(range(len(OPP_AT_K)), key=lambda j: abs(OPP_AT_K[j][0] - x))
            O['K'][i]+= OPP_PL_LEARN*(clip(w / x, 0.4, 1.1) - O['K'][i])

def opp_pl_move(t, e, qv, rate, acc):
    '''Spec 0055: way (m) of the car sideways in t s toward an offset e m (>= 0) away: OPP_PL_LAG behind the command, whose
    speed grows from qv by acc up to rate.'''
    t= max(0.0, t - OPP_PL_LAG)
    qv= clip(qv, 0.0, rate)
    t1= (rate - qv) / max(0.1, acc)
    x= qv*t + 0.5*acc*t*t if t < t1 else qv*t1 + 0.5*acc*t1*t1 + rate*(t - t1)
    return min(max(0.0, e), x)

def opp_pl_turn(prof):
    '''Spec 0055: the next corner of the profile of opp_at_profile(): (turn-in, apex (m ahead), side of the inside +-1) or
    None. Turn-in 0 = in the corner now.'''
    d0, h, _, kp, _, _, _= prof
    n= len(kp)
    i= 0
    while i < n and abs(kp[i]) < OPP_PL_KMIN:
        i+= 1
    if i >= n:
        return None
    sd= 1 if kp[i] > 0 else -1
    j= m= i
    while j < n and kp[j]*sd >= OPP_PL_KMIN:
        if kp[j]*sd > kp[m]*sd:
            m= j
        j+= 1
    return max(0.0, d0 + i*h), max(0.0, d0 + m*h), sd

def opp_pl_sim(P, prof, turn, v, e0, ds, vo, dn, sd, lim, ka, rate, acc, slow):
    '''Spec 0055: both cars over the next opp_at_t s, along and across the track. We (speed v, offset e0 m from the planned
    line) move at up to `rate` m/s (acc m/s^2) to opp_pl_w beside the car on side sd; closer than a car length only once opp_pl_clear beside
    it. The car (ds m ahead, speed vo, dn m beside our planned line there) keeps to that line (dn fades over OPP_PL_FADE m)
    at the speeds of the profile. Returns (ok, t_reach, t_move, end): ok = past it before the turn-in of the next corner, or at
    the turn-in far enough beside it (opp_pl_in / opp_pl_out), or past it at the end; end = our lead at that moment (m).'''
    d0, h, lane, kp, f, vp, c= prof
    n= len(vp)
    gr, ln, dt= P['opp_ql_grip'], P['opp_len'], OPP_AT_DT
    cap= []
    s0= sd*P['opp_pl_w']
    for i in range(n):
        x= vp[i]
        if kp[i] != 0.0:
            s= opp_shift(lane[i], s0, lim) - lane[i]
            k= kp[i] / max(0.3, 1.0 - kp[i]*s)
            if abs(k) > abs(kp[i])*(1.0 + OPP_QL_KREL):
                x= min(x, path_vlim(P, k, f[i]*gr))
        cap.append(x)
    for i in range(n - 2, -1, -1):
        if cap[i] > cap[i + 1]:
            cap[i]= min(cap[i], math.sqrt(cap[i + 1]*cap[i + 1] + 2.0*opp_ql_brake(P, cap[i + 1])*h))
    xu, xh, vu, vh, e, ev, t= 0.0, ds, max(1.0, v), max(0.0, vo), e0, 0.0, 0.0
    tr= tm= None
    ti= turn[0] if turn is not None else None
    g= -ds
    for _ in range(int(P['opp_at_t'] / dt)):
        t+= dt
        a= min(OPP_FR_AMAX, OPP_FR_POW / vu) - OPP_FR_DRAG*vu*vu
        iu= min(n - 1, int((xu - d0) / h))
        vu= max(1.0, min(vu + a*dt, max(cap[iu], vu - OPP_FR_LEAD_BMAX*dt)))
        ih= min(n - 1, int((xh - d0) / h))
        if not slow:
            w= max(5.0, vh)
            a= ka*(min(OPP_FR_AMAX, OPP_FR_POW / w) - OPP_FR_DRAG*w*w)
            vh= max(0.0, min(vh + a*dt, max(c[ih], vh - OPP_FR_LEAD_BMAX*dt)))
        xu+= vu*dt
        xh+= vh*dt
        nr= clip(lane[ih] + dn*math.exp(-max(0.0, xh - ds) / OPP_PL_FADE), -lim - 0.5, lim + 0.5)
        want= clip(nr + s0, -lim, lim) - lane[iu]
        if t > OPP_PL_LAG:
            x= want - e
            ev+= clip(clip(math.copysign(math.sqrt(2.0*acc*abs(x)), x), -rate, rate) - ev, -acc*dt, acc*dt)
            e= want if ev*dt*x > x*x else e + ev*dt
        clear= (lane[iu] + e - nr)*sd >= P['opp_pl_clear']
        if clear and tm is None:
            tm= t
        g= xu - xh
        if tr is None and g > -ln - P['opp_gap']:
            tr= t
        if not clear and g > -ln - OPP_PL_NOSE and g < 0.5*ln:
            xu, vu= xh - ln - OPP_PL_NOSE, min(vu, max(1.0, vh))    # still behind it: held up
            g= xu - xh
        if g >= ln + P['opp_at_m']:
            return True, tr, tm, g
        if ti is not None and ti > 0.0 and xu >= ti:
            need= (P['opp_pl_in'] - 1.0)*ln if sd == turn[2] else P['opp_pl_out']*ln
            return clear and g >= need, tr, tm, g
    return False, tr, tm, g

def opp_plan(P, O, G, dfs, cars, rec, y, v, q, lim, n_line, rate, acc, vp_at, corner):
    '''Spec 0055: the attack plan. State O['pl'] = {'s': 0 follow, 1 attack, 2 beside, 3 dropping back, 'sd': side, 'n':
    simulations in a row for / against, 'cool': m until a new attack may start, 'qt': target offset, 'gate': checked before
    this corner, 'old': the car ahead is slow, the rule of spec 0054 is used}. The car it is about carries c['tgt'].
    Returns (state for --log: 0 follow, -1 follow and no new attack yet, 1 attack, 5 beside, 6 dropping back; side; target
    offset q_t (m); car or None).'''
    F= O.setdefault('pl', dict(PL0))
    opp_pl_model(O, P, cars, vp_at)
    L= G['len']
    if F['cool'] > 0.0:
        F['cool']-= v*OPP_DT
    tg= None
    if F['s'] in (1, 2, 3):
        for c in cars:
            if c.get('tgt'):
                tg= c
        if tg is None or tg['ds'] < -P['opp_len'] - P['opp_at_m'] or tg['ds'] > P['opp_pl_ds'] + 20.0:
            F['s'], F['n'], F['qt']= 0, 0, 0.0      # past it (or lost from sight)
    if F['s'] == 0:
        tg= None
        for c in cars:
            if P['opp_len'] < c['ds'] <= P['opp_pl_ds'] and c['cl'] is not None and c['age'] >= OPP_AT_AGE and abs(c['n']) < lim + 1.5 and \
                    (tg is None or c['ds'] < tg['ds']):
                tg= c
    for c in cars:
        c['tgt']= c is tg
    if tg is None:
        return 0, 0, 0.0, None

    def target(sd):
        return clip(tg['n'] + sd*P['opp_pl_w'], -lim, lim) - n_line(tg['ds'])

    if P['opp_pl_gate_t'] > 0 and F['s'] in (1, 2) and corner is not None:
        # The last moment to get back behind it is the braking point: enough beside it there or not at all.
        if corner[0] <= P['opp_pl_gate_t']*v and not F['gate']:
            F['gate']= True
            kg= G['kp'][int(((dfs + corner[1]) % L) // G['h']) % G['nn']]     # at its slowest point
            need= P['opp_pl_gate_in'] if F['sd']*kg > 0.0 else P['opp_pl_gate_out']
            if P['opp_len'] + 4.0 > tg['ds'] > need and tg['vo'] > P['opp_at_slow']*vp_at(tg['ds']):
                F['s'], F['n']= 3, 0
        elif corner[0] > 2.0*P['opp_pl_gate_t']*v:
            F['gate']= False                # the next corner
    if F['s'] == 3:
        F['n']+= 1
        if tg['ds'] > P['opp_len'] + 1.0 or F['n']*OPP_DT > OPP_PL_BACK_T:
            F['s'], F['n'], F['qt']= 0, 0, 0.0
            F['cool']= max(OPP_PL_COOL*v, 0.0 if corner is None else corner[1])
        else:
            return 6, F['sd'], F['qt'], tg

    if F['s'] == 2 or F['s'] == 1 and tg['ds'] < P['opp_len']:
        if tg['ds'] > P['opp_len'] + 1.5:
            F['s'], F['n']= 1, 0            # it got away again: decide anew
        else:
            F['s']= 2
            x= target(F['sd'])
            if abs(x - F['qt']) > OPP_PL_QHYS:
                F['qt']= x                  # beside it: our own lane, no small corrections
            return 5, F['sd'], F['qt'], tg
    F['k']-= 1
    if F['k'] <= 0:
        F['k']= OPP_AT_EVERY
        save= [(a, b) for (a, _), b in zip(OPP_AT_K, O['K'])]
        prof= opp_at_profile(P, G, dfs, rec, save)
        turn= opp_pl_turn(prof)
        slow= tg['vo'] < P['opp_at_slow']*prof[5][min(len(prof[5]) - 1, int((tg['ds'] - prof[0]) / prof[1]))] and tg['acc'] < OPP_AT_SLOW_A
        best= None
        for sd in ((F['sd'],) if F['s'] == 1 else (1, -1)):
            nt= tg['n'] + sd*P['opp_pl_w']
            if not slow and turn is not None and turn[0] <= 0.0 and F['s'] == 0:
                break                       # in a corner: no new attack
            if any(c is not tg and -P['opp_side_len'] < c['ds'] < tg['ds'] + OPP_PASS_AHEAD and
                   abs(c['n'] - nt) < P['opp_side_w'] for c in cars):
                continue                    # another car there
            if sd*(nt - n_line(0.0)) > 0 and any(abs(c['ds']) < P['opp_side_len'] and (c['n'] - y)*sd > 0 for c in cars if c is not tg):
                continue
            r= opp_pl_sim(P, prof, turn, v, y - prof[2][0], tg['ds'], tg['vo'], tg['n'] - n_line(tg['ds']), sd, lim, O['ka'], rate,
                          acc[sd], slow)
            if r[0] and (best is None or r[3] > best[1][3]):
                best= (sd, r)
        F['why']= best
        if F['s'] == 1:
            F['n']= 0 if best is not None else F['n'] + 1
            if F['n'] >= int(P['opp_pl_no']):
                F['s'], F['n'], F['qt']= 0, 0, 0.0
                # Not before the corner ahead is over (or for a while on a straight).
                F['cool']= max(OPP_PL_COOL*v, 0.0 if turn is None or turn[1] > OPP_PL_CORNER else turn[1])
        else:
            due= best is not None and best[1][1] is not None and best[1][1] <= (best[1][2] or 0.0) + P['opp_pl_t']
            F['n']= F['n'] + 1 if due and (F['cool'] <= 0.0 or slow) else 0
            if F['n'] >= int(P['opp_pl_ok']):
                F['s'], F['sd'], F['n'], F['gate']= 1, best[0], 0, False
    if F['s'] == 1:
        x= target(F['sd'])
        if abs(x - F['qt']) > OPP_PL_QHYS or F['qt'] == 0.0:
            F['qt']= x
        return 1, F['sd'], F['qt'], tg
    return (-1 if F['cool'] > 0.0 else 0), 0, 0.0, tg

def opp_at_corner(prof):
    '''Spec 0047: (distance to our next braking point, distance to the slowest point of that corner (m), planned
    speed there (m/s)) from the profile of opp_fr_profile(); None if there is none within it.'''
    u= prof['u']
    n, i= len(u), 0
    while i < n - 1 and u[i + 1] >= u[i] - 0.3:
        i+= 1
    if i >= n - 1:
        return None
    j= i
    while j < n - 1 and u[j + 1] <= u[j]:
        j+= 1
    return i*OPP_FR_STEP, j*OPP_FR_STEP, u[j]

def opp_at_room(n_line, lim, sd, need, x0, x1):
    '''Spec 0047: True if the planned line leaves room for the shift `need` (m toward side sd) all the way from
    x0 to x1 m ahead (beside the car).'''
    if need <= 0.0:
        return True
    while True:
        if lim - sd*n_line(x0) < need:
            return False
        if x0 >= x1:
            return True
        x0= min(x1, x0 + OPP_FR_STEP)

def att_cols(st):
    '''Spec 0047, --log: TelemetryLogger.ATT_COLUMNS of this step.'''
    a= tuple(st.get('att_diag') or ())
    return a + ('',)*(13 - len(a)) + (st.get('off_mode', ''), 2 if st.get('rival', 0) > 0 else 1 if st.get('near', 0) > 0 else '')

def opp_bnd_move(prev, want, free, step):
    '''Spec 0045 (D): upper bound of the commanded line moved from prev (None = none) toward `want`
    (OPP_INF = none) by at most `step` m; `free` = the line without it (a new bound starts there, one that
    has gone is dropped there). Returns the bound or None.'''
    if want >= OPP_INF:
        if prev is None or prev + step >= free:
            return None
        return prev + step
    if prev is None:
        prev= max(free, want)
    return clip(want, prev - step, prev + step)

def opp_step(st, P, S, plan, line_pos, speed, v_react, offtrack):
    '''Spec 0041: opponent logic of one step (state in st['opp']). Returns (adj, vlim):
    adj = (q, lo, hi, lim, hw, off) for opp_line() (m, frame of the commanded line) or None (line
    untouched), vlim = target speed limit (km/h) or None. Without a car within opp_range and
    with no line offset left it returns (None, None) at once and keeps no state (driver unchanged).
    1. Each sector with a car closer than opp_range gives a car: the sector centre gives its along-track
       distance ds and lateral position n (track frame: on the planned line's map the point is projected
       onto the mapped centre line, so curves are taken into account; without a map the track is taken
       as straight along the car's heading + angle), the sector edges an interval lo..hi of n. A car is
       matched to last step's (OPP_MATCH_*): its interval is intersected with the old one (widened by
       OPP_LAT_DRIFT, OPP_LAT_DRIFT_C in curves; a sector border crossing pins the car down), the
       closing speed (drop of the distance per step) is filtered with opp_filt.
    2. Following (A): every car ahead (ds > opp_len) whose interval comes within opp_lane_w of the path
       we drive (commanded line + offset, joining from our position over OPP_JOIN) gives
       v = -b*t + sqrt((b*t)^2 + 2*b*g + vo^2), g = ds - opp_len - opp_gap, b = opp_decel,
       vo = its speed (ours minus the closing speed): we can still stop behind it if it brakes at b now
       and we do t later; t = opp_tgap if its best estimate n is in the lane, else 0 (only possibly in
       the lane). vlim = the lowest.
    3. Overtaking (B): the nearest car within opp_pass_dist ahead on our racing line (offset 0) that is
       slower (closing > opp_pass_cl, the following limit holds us back, or an overtake of it is in
       progress) is passed on a side where the target n = hi + opp_pass_w (left) / lo - opp_pass_w
       (right), cut to the track (opp_edge), still clears its best estimate by opp_lane_w and no other
       car is in the way; the shorter move first (the current side kept unless the other is
       OPP_SIDE_HYST shorter; once q has moved OPP_SIDE_LOCK toward it, only that side). Target offset
       q_t = that n - our line there; with no side free it is kept for OPP_HOLD steps. With a slow
       corner ahead (opp_slow_dist()) an overtake that would not be done before it at the closing speed
       now is not started / is given up, unless the car is less than opp_commit ahead. q moves to q_t
       at opp_q_rate.
    4. Alongside (C): a car within -opp_side_len .. opp_side_len + v*OPP_SIDE_T along the track, left (right) of us, keeps the
       commanded line opp_side_w right (left) of it (never more than OPP_PUSH from where we are now),
       and q does not move toward it.
    5. Start (D): within opp_start_dist of distRaced opp_tgap *= opp_start_k and opp_lane_w, opp_side_w
       += opp_start_w.
    6. Net (spec 0042, opp_nn > 0.5, at least one car tracked): opp_nn_forward() on compact features of
       the lead car (the overtaken one, else the one setting the limit, else the nearest ahead within
       opp_pass_dist), the cars alongside, our speed, the plan ahead and the offset corrects q_t and the
       following limit and may cap the speed (OPP_NN_*); then C and the edge (opp_shift) apply as before.
    7. Offset line (spec 0043, opp_ql > 0.5, planned line G): an overtake stopped by the slow corner
       rule of 3 goes on if opp_ql_gain() on the shifted line (opp_ql_scan() toward the target) is at
       least the car's distance + opp_len + opp_gap + opp_ql_need; while q or q_t != 0 the speed is
       capped by opp_ql_cap() on the line shifted by the predicted offset. The offset moves at
       opp_q_rate (back to the line slower at speed: opp_q_v0) with its rate changing by at most
       opp_q_acc (S-shaped moves; off when <= 0).
    8. Free pace (spec 0045, opp_free > 0.5, planned line G): 2 uses opp_fr_limit(); 3 takes a car only when
       we catch it within opp_fr_tc s (pace ratio, opp_fr_profile()) or the limit holds us back, and gives
       an overtake up that did not come closer for opp_fr_give s; the bounds of 4 move at opp_bnd_rate.
    9. Late offset (spec 0046, opp_sh > 0.5 on top of 8): 3 starts an overtake only when we catch the car
       within the time of the sideways move + opp_sh_t or are held back by it, and if opp_sh_room(); the
       offset is an OppOffset (smaller ahead of the edge), q moves at opp_sh_rate / opp_sh_back with
       opp_sh_acc.
    10. Attack with a chance (spec 0047, opp_at > 0.5 on top of 9): the simulation opp_at_sim() for each free side
       decides: 3 starts an overtake when it ends in a pass and the move is due (we reach the car within the time
       of the move + opp_sh_t), gives it up when the pass fails by more than opp_at_keep for OPP_AT_LOST steps
       (not with the car less than opp_at_commit ahead); the slow corner rule and "held back" no longer count.
       A slow car (opp_at_slow) is driven around by the rule of 9. O['rec']: speeds of the cars ahead by place.
    11. First lap in a crowd (spec 0048): opp_at_dir - the grip limit of 10 only for a move away from the line toward
       the inside of the curve; opp_nm_cl - without a plan 3 starts only on a car we close in on that fast (and not
       past a nearer one); opp_in_w - the bumper rule of 2 with a wider band, also without a plan; opp_lap_pace - a
       car slower on average than this fraction of our plan is driven around by the rule of 9.
    12. Fewer contacts (spec 0054): 2 also takes a car close ahead of where we are now (opp_near_d) or are heading
       (opp_hit_t); 4 stops a move toward a car alongside earlier (opp_side_vt); a slow (spun) car gets more room
       in 3 and 4 (opp_slow_v).
    13. Attack plan (spec 0055, opp_plan > 0.5 with a planned line): opp_plan() replaces the choice of 3; 2 lets us drive
       up beside the car we attack once our sideways distance is enough, lets us drop back when we are not clearly ahead
       of it before the braking point (opp_pl_gate_*) and keeps opp_pl_gap more room behind a car in corners; 4 counts
       a car ahead as alongside only shortly before we are beside it (opp_pl_side_t). Cars clearly slower than us
       (opp_pl_pace) are left to the rule of 10.'''
    o= S.get('opponents')
    O= st.get('opp')
    rng= P['opp_range']
    dets= []
    if type(o) is list and len(o) == OPP_SECTORS:
        for i in range(OPP_SECTORS):
            if o[i] < rng:
                dets.append((i, o[i]))
    if not dets and (O is None or O['q'] == 0.0):
        if O is not None:
            O['cars'], O['side']= [], 0
            O['hi_e']= O['lo_e']= O['off']= None    # specs 0045, 0046
        st['opp_diag']= None
        return None, None
    if O is None:
        O= st['opp']= {'cars': [], 'q': 0.0, 'side': 0, 'qt': 0.0, 'hold': 0}
    angle, tpos= S['angle'], S['trackPos']
    dfs= S.get('distFromStart', 0.0)
    ca, sa= math.cos(angle), math.sin(angle)
    G= plan['path'] if plan is not None else None
    if G is not None:
        hw= 0.5*G['w']
        y= tpos*hw
        cx0, cy0, th0, lane0, _= path_pose(G, dfs)
        cgx, cgy= cx0 - y*math.sin(th0), cy0 + y*math.cos(th0)
        phi= th0 - angle
        cp, sp= math.cos(phi), math.sin(phi)
        L= G['len']
        ps= st.get('path')
        o_line= ps['o'] if ps is not None and ps.get('G') is not None else y - lane0
        blend= max(1.0, P['path_blend'])

        def n_line(ds):
            return path_pose(G, dfs + ds)[3] + o_line*math.exp(-max(0.0, ds) / blend)

        def tpt(x, yl):
            px, py= cgx + x*cp - yl*sp, cgy + x*sp + yl*cp
            s= dfs + x*ca + yl*sa
            for _ in range(OPP_PROJ_IT):
                cx, cy, th, _, _= path_pose(G, s)
                dx, dy= px - cx, py - cy
                t= dx*math.cos(th) + dy*math.sin(th)
                s+= t
                if abs(t) < 0.01:
                    break
            return (s - dfs + 0.5*L) % L - 0.5*L, -dx*math.sin(th) + dy*math.cos(th)
    else:
        hw= 0.5*st.get('track_width', TRACK_WIDTH_DEFAULT)
        y= tpos*hw
        n_lp= line_pos*hw

        def n_line(ds):
            return n_lp

        def tpt(x, yl):
            return x*ca + yl*sa, y - x*sa + yl*ca
    # 1. Cars in the track frame, matched to last step.
    cars= []
    prev= O['cars']
    wide= hw + OPP_OFF
    sec= math.radians(OPP_SECTOR_DEG)
    for i, d in dets:
        a0= math.radians(-180.0 + OPP_SECTOR_DEG*i)
        ac= a0 + 0.5*sec
        ds, n= tpt(d*math.cos(ac), -d*math.sin(ac))
        na= tpt(d*math.cos(a0), -d*math.sin(a0))[1]
        nb= tpt(d*math.cos(a0 + sec), -d*math.sin(a0 + sec))[1]
        lo, hi= min(na, nb, n), max(na, nb, n)
        if hi >= -wide and lo <= wide:
            lo, hi= max(lo, -wide), min(hi, wide)
        m= None
        for c in prev:
            di= abs(c['i'] - i)
            di= min(di, OPP_SECTORS - di)
            if di <= OPP_MATCH_DI and abs(c['d'] - d) < OPP_MATCH_D and (m is None or abs(c['d'] - d) < abs(m['d'] - d)):
                m= c
        cl= None
        if m is not None:
            dr= OPP_LAT_DRIFT_C
            if G is not None and abs(map_interp(plan, plan['kappa'], dfs + ds)) < 1.0 / OPP_DRIFT_R:
                dr= OPP_LAT_DRIFT
            dr*= OPP_DT
            l2, h2= max(lo, m['lo'] - dr), min(hi, m['hi'] + dr)
            if l2 <= h2:
                lo, hi= l2, h2
            raw= (m['d'] - d) / OPP_DT
            cl= raw if m['cl'] is None else m['cl'] + P['opp_filt']*(raw - m['cl'])
        cars.append({'i': i, 'd': d, 'ds': ds, 'n': clip(n, lo, hi), 'lo': lo, 'hi': hi, 'cl': cl,
                     'cos': max(0.5, abs(math.cos(ac))),
                     'rho': None if m is None else m['rho'], 'tc': OPP_INF,    # spec 0045
                     'age': 0 if m is None else m['age'] + 1,                  # spec 0047: steps tracked,
                     'vop': None if m is None else m.get('vo'),                # its speed last step,
                     'acc': 0.0 if m is None else m['acc'],                    # acceleration (filtered),
                     'rel': 0 if m is None else m['rel'],                      # last clearly ahead 1 / behind -1
                     'pm': None if m is None else m.get('pm'),                 # spec 0048: mean pace
                     'tgt': m is not None and m.get('tgt', False),             # spec 0055: the car we attack,
                     'pp': None if m is None else m.get('pp')})                # its mean pace
    O['cars']= cars
    start= S.get('distRaced', 0.0) < P['opp_start_dist']
    wl= P['opp_lane_w'] + (P['opp_start_w'] if start else 0.0)
    sw= P['opp_side_w'] + (P['opp_start_w'] if start else 0.0)
    tg= max(0.0, P['opp_tgap'])*(P['opp_start_k'] if start else 1.0)
    b= max(1.0, P['opp_decel'])
    lim= max(0.0, hw - P['opp_edge'])
    q= O['q']
    v= max(0.0, speed) / 3.6*ca
    # Spec 0043: offset line speed needs the planned line.
    ql_on= P['opp_ql'] > 0.5 and G is not None
    qp_on= P['opp_ql_pass'] > 0.5 and G is not None
    ql_slope= max(0.0, P['opp_q_rate']) / max(v, OPP_QL_VMIN)   # m of offset per m driven
    ql_ok, ql_cap= None, None
    # Spec 0045: profile ahead, pace ratio and time to catch of every car ahead.
    fr= P['opp_free'] > 0.5 and G is not None and plan is not None
    sh= fr and P['opp_sh'] > 0.5    # spec 0046
    fr_tc, fr_lim= fr and P['opp_fr_tc'] > 0 or sh, fr and P['opp_fr_b'] > 0
    prof= opp_fr_profile(P, plan, dfs, v) if (fr_tc or fr_lim) and cars else None
    off= None                       # spec 0046: offset ahead, the one of the last step while q is kept
    if sh:
        lim= max(0.0, lim - P['opp_sh_ev']*v)
        off= O.get('off') if q != 0.0 else None
    def n_q(ds):                    # our line at ds with the offset now
        if off is None:
            return opp_shift(n_line(ds), q, lim)
        return n_line(ds) + off(ds + v*OPP_DT, 0.0)
    at= P['opp_at'] if sh else 0.0      # spec 0047
    corner= opp_at_corner(prof) if at > 0 and prof is not None else None
    ex= 0.0                         # spec 0047: extra time gap into a corner while waiting behind a car
    pl= P['opp_plan'] > 0.5 and at > 0.5 and not offtrack      # spec 0055
    if pl and P['opp_pl_pace'] > 0:
        F= O.setdefault('pl', dict(PL0))
        c1= None                    # nearest car ahead
        for c in cars:
            if c['vop'] is not None and c['ds'] > 0.0:
                x= c['vop'] / max(OPP_QL_VMIN, map_interp(plan, plan['v'], dfs + c['ds']) / 3.6)
                c['pp']= x if c['pp'] is None else c['pp'] + OPP_PL_PACE_W*(x - c['pp'])
            if P['opp_len'] < c['ds'] <= P['opp_pl_ds'] and (c1 is None or c['ds'] < c1['ds']):
                c1= c
        if F['s'] == 0 and O['side'] == 0 and c1 is not None and c1['pp'] is not None:
            F['old']= c1['pp'] < P['opp_pl_pace']       # never changed during an attack
        pl= not F['old']
    vlat= (-S['speedX']*sa + S.get('speedY', 0.0)*ca) / 3.6     # spec 0054: our lateral speed (m/s, > 0 = to the left)
    if at > 0.5 and P['opp_ex_t'] > 0 and O['side'] == 0 and corner is not None and corner[0] <= 0.5*v:
        ex= P['opp_ex_t']
    pl_gap= 0.0                     # spec 0055: more room behind a car in and before a corner
    if pl and P['opp_pl_gap'] > 0 and O.get('pl', PL0)['s'] not in (1, 2) and prof is not None:
        j= int((dfs % L) // G['h'])
        if max(abs(G['kp'][(j + i) % G['nn']]) for i in range(int(1.2*v / G['h']) + 1)) > OPP_PL_KMIN:
            pl_gap= P['opp_pl_gap']
    at_acc= max(0.1, P['opp_sh_acc'])
    at_dir= at > 0 and P['opp_at_dir'] > 0.5     # spec 0048
    acc_side= {1: at_acc, -1: at_acc}             # spec 0048: limit of a move toward the left / right
    if at > 0 and P['opp_at_lat'] > 0:
        # Spec 0047: lateral grip left by the planned curve here (and a moment ahead) for moving the offset.
        for s in (0.0, 0.3*v):
            j, _, _= path_at(G, dfs + s)
            a= P['opp_at_lat']*(path_alat(P, v, G['f'][j] if G.get('f') else 1.0) - v*v*abs(G['kp'][j]))
            if not at_dir:
                at_acc= min(at_acc, a)
            elif G['kp'][j] != 0.0:
                # Spec 0048: only a move toward the inside of the curve needs the grip left (kp > 0 = left turn).
                sd= 1 if G['kp'][j] > 0.0 else -1
                acc_side[sd]= min(acc_side[sd], a)
        at_acc= max(OPP_AT_ACC_MIN, at_acc)
        if at_dir:
            acc_side= {sd: max(OPP_AT_ACC_MIN, x) for sd, x in acc_side.items()}
        else:
            acc_side= {1: at_acc, -1: at_acc}
    # 2. Following limit.
    # Spec 0053: before the track is known, with a free road ahead (nothing to brake for in view), the car ahead is
    # expected to keep its speed (spec 0045 B without the profile) instead of braking at opp_decel now (spec 0041).
    nm_fr= P['opp_nm_fr'] > 0 and not fr_lim and v_react > speed + P['opp_nm_fr']
    nq0= n_q(0.0)
    vlim, lead_f= None, None
    for c in cars:
        c['vo']= v if c['cl'] is None else max(0.0, v - c['cl'] / c['cos'])
        if pl and c.get('tgt') and O.get('pl', PL0)['s'] == 3 and c['ds'] > 0.0:
            # Spec 0055: not enough beside it at the braking point: back behind it.
            vs= max(0.0, c['vo'] - P['opp_pl_vback'])
            if vlim is None or vs < vlim:
                vlim, lead_f= vs, c
        if c['ds'] <= P['opp_len']:
            in_on= P['opp_in_w'] > 0 and (P['opp_in_l1'] <= 0.5 or S.get('lastLapTime', 0.0) <= 0.0)   # spec 0048
            in_w= P['opp_in_w'] if in_on else OPP_FR_N_IN
            if (fr_lim or in_on) and c['ds'] > OPP_FR_DS_IN and c['cl'] is not None and abs(c['n'] - y) < in_w:
                # Spec 0045 (B): bumper to bumper (spec 0041 had no limit here: we kept pushing it).
                vs= max(0.0, c['vo'] - OPP_FR_V_IN)
                if vlim is None or vs < vlim:
                    vlim, lead_f= vs, c
            continue
        if fr_tc and c['cl'] is not None:
            rho= c['vo'] / opp_fr_at(prof['u'], c['ds'])
            c['rho']= rho if c['rho'] is None else c['rho'] + OPP_FR_RHO*(rho - c['rho'])
            c['tc']= (opp_fr_at(prof['t'], c['ds'] - P['opp_len'] - P['opp_gap'])*c['rho'] / (1.0 - c['rho'])
                      if c['rho'] < 1.0 - OPP_FR_EPS else OPP_INF)
        nm= n_q(c['ds']) + (y - nq0)*math.exp(-c['ds'] / OPP_JOIN)
        if at > 0.5 and P['opp_at_pred'] > 0 and O['side'] != 0 and c['cl'] is not None and c['cl'] > 0.5:
            # Spec 0047: where the line will be when we reach it, the overtake's move going on meanwhile.
            t= min(2.0, max(0.0, c['ds'] - P['opp_len'] - P['opp_gap']) / c['cl'])
            nm+= O['side']*clip(P['opp_at_pred']*t*min(P['opp_sh_rate'], 0.5*at_acc*t), 0.0, max(0.0, (O['qt'] - q)*O['side']))
        hit= c['ds'] < P['opp_near_d'] and abs(c['n'] - y) < P['opp_hit_w']     # spec 0054
        if not hit and c['cl'] is not None and v > c['vo'] + 0.3:
            tc= (c['ds'] - P['opp_len']) / (v - c['vo'])
            # Spec 0054: we are about to touch it where we are heading now.
            hit= tc < P['opp_hit_t'] and abs(c['n'] - y - vlat*tc) < P['opp_hit_w']
        if not hit and (c['hi'] < nm - wl or c['lo'] > nm + wl):
            continue
        if pl and c.get('tgt') and O.get('pl', PL0)['s'] in (1, 2) and v > c['vo'] + 0.3:
            # Spec 0055: our sideways distance to the car we attack when we reach it, the move going on until then.
            sd= O['pl']['sd']
            tc= max(0.0, c['ds'] - P['opp_len']) / (v - c['vo'])
            if (y - c['n'])*sd + opp_pl_move(tc, (O['pl']['qt'] - q)*sd, O.get('qv', 0.0)*sd, P['opp_sh_rate'], acc_side[sd]) >= P['opp_pl_clear']:
                continue
        # Only possibly in our lane (its best estimate is not): stopping distance only, no time gap
        # (the sector cannot place a car 20+ m ahead within a lane; closer, it can).
        t= tg if hit or abs(c['n'] - nm) < wl else 0.0
        g= c['ds'] - P['opp_len'] - P['opp_gap']
        if fr_lim:
            vs= opp_fr_limit(P, prof, c['ds'] - (ex*c['vo'] if t > 0 else 0.0) - (pl_gap if t > 0 else 0.0), c['vo'], t)
        elif nm_fr:
            vs= opp_fr_limit(P, OPP_NM_PROF, c['ds'], c['vo'], t)     # spec 0053
        else:
            vs= max(0.0, -b*t + math.sqrt(max(0.0, (b*t)**2 + 2.0*b*g + c['vo']**2)))
        if vlim is None or vs < vlim:
            vlim, lead_f= vs, c
    if at > 0:
        # Spec 0047: speeds of the cars ahead by place, cars passed, the two-car simulation.
        rec= O.setdefault('rec', {})
        for c in cars:
            if c['vop'] is not None:
                c['acc']+= 0.1*(clip((c['vo'] - c['vop']) / OPP_DT, -30.0, 30.0) - c['acc'])
            if abs(c['ds']) > 0.6*P['opp_len'] and abs(c['ds']) < OPP_AT_REC_D:
                r= 1 if c['ds'] > 0 else -1
                if c['rel']*r < 0:
                    O['np']= O.get('np', 0) - r
                c['rel']= r
            if P['opp_at_rec'] > 0.5 and c['age'] >= OPP_AT_AGE and P['opp_len'] < c['ds'] < OPP_AT_REC_D and c['vo'] > OPP_QL_VMIN:
                rec[int(((dfs + c['ds']) % L) // OPP_FR_STEP)]= c['vo']
            if P['opp_lap_pace'] > 0 and c['ds'] > 0.0 and c['cl'] is not None:
                # Spec 0048: mean pace of the car against our plan at its place.
                x= c['vo'] / max(OPP_QL_VMIN, map_interp(plan, plan['v'], dfs + c['ds']) / 3.6)
                c['pm']= x if c['pm'] is None else c['pm'] + OPP_LAP_W*(x - c['pm'])
        O['at_k']= O.get('at_k', 0) - 1
        if O['at_k'] <= 0 or O.get('at_c') is None:
            O['at_k'], O['at_c'], O['at_p']= OPP_AT_EVERY, {}, None

        def at_eval(c, sd, nt, nl):
            key= (sd, c['i'])
            res= O['at_c'].get(key)
            if res is None:
                if O['at_p'] is None:
                    O['at_p']= opp_at_profile(P, G, dfs, rec)
                pr= O['at_p']
                vh= pr[5][min(len(pr[5]) - 1, int((c['ds'] - pr[0]) / pr[1]))]
                slow= c['age'] >= OPP_AT_AGE and c['vo'] < P['opp_at_slow']*vh and c['acc'] < OPP_AT_SLOW_A
                if P['opp_lap_pace'] > 0 and c['age'] >= OPP_LAP_AGE and c['pm'] is not None and c['pm'] < P['opp_lap_pace']:
                    slow= True      # spec 0048: a lapped / slow car
                tm= max(0.0, (c['n'] - nl - q)*sd + wl)
                tm= max(tm / max(0.1, P['opp_sh_rate']), 2.0*math.sqrt(tm / acc_side[sd])) + 0.2
                res= O['at_c'][key]= opp_at_sim(P, pr, v, c['ds'], c['vo'], nt - nl, lim, tm, slow) + (slow, c['vo'] / vh)
            return res
    at_s, at_r, at_l= 0, None, None
    # 3. Overtaking.
    side, q_t, lead= 0, 0.0, None
    d_slow, slow_done= None, False
    if pl:
        at_s, side, q_t, at_l= opp_plan(P, O, G, dfs, cars, rec, y, v, q, lim, n_line, P['opp_sh_rate'], acc_side,
                                        lambda d: max(OPP_QL_VMIN, map_interp(plan, plan['v'], dfs + d) / 3.6), corner)
        lead= at_l if side != 0 else None
        F= O['pl']
        at_r= (F['why'][1][3], F['why'][1][1], F['why'][1][2], None, None, False, 0.0) if F['why'] is not None else None
        O['hold']= 0
    elif P['opp_pass'] > 0.5 and not offtrack:
        nm_d= OPP_INF       # spec 0048: nearest car in our lane we do not attack before the track is known
        for c in cars:
            if c['ds'] <= 0.0 or c['ds'] > P['opp_pass_dist'] or (lead is not None and c['ds'] >= lead['ds']):
                continue
            nl= n_line(c['ds'])
            if c['hi'] < nl - wl or c['lo'] > nl + wl:
                continue
            if G is None and O['side'] == 0 and P['opp_at'] > 0.5 and P['opp_at_nomap'] > 0 and c['vo'] >= P['opp_at_nomap']*v:
                continue        # spec 0047: no plan to simulate with: only clearly slower cars
            if G is None and O['side'] == 0 and P['opp_nm_cl'] > 0 and (c['cl'] is None or c['cl'] < P['opp_nm_cl']) and \
                    (P['opp_nm_d'] <= 0 or S.get('distRaced', 0.0) < P['opp_nm_d']):
                nm_d= min(nm_d, c['ds'])
                continue        # spec 0048: no plan: only a car we clearly close in on
            if at > 0.5:        # spec 0047: the simulation decides below
                slower= c['age'] >= OPP_AT_AGE or O['side'] != 0
            elif sh:            # spec 0046: whether it is time to move is decided below
                slower= c['tc'] < OPP_SH_TC or O['side'] != 0
            elif fr_tc:         # spec 0045: an obstacle only when we are about to catch it
                slower= c['tc'] < P['opp_fr_tc']*(OPP_FR_KEEP if O['side'] != 0 else 1.0)
            else:
                slower= (c['cl'] is not None and c['cl'] > P['opp_pass_cl']) or O['side'] != 0
            if slower or (c is lead_f and vlim*3.6 < v_react):
                lead= c
        if lead is not None and lead['ds'] > nm_d:
            lead= None          # spec 0048: not past a nearer car we do not attack
        if fr and P['opp_fr_give'] > 0:
            # Spec 0045 (C): an overtake that does not come closer is given up, then a pause.
            if O.get('cool', 0) > 0:
                O['cool']-= 1
                lead= None
            elif lead is None or O['side'] == 0:
                O['near'], O['stall']= None, 0
            elif O.get('near') is None or lead['ds'] < O['near'] - 1.0 or lead['ds'] > O['near'] + 20.0:
                O['near'], O['stall']= lead['ds'], 0     # (or another car)
            else:
                O['stall']+= 1
                if O['stall']*OPP_DT > P['opp_fr_give'] and lead['ds'] > P['opp_commit']:
                    O['cool'], O['near'], O['stall']= int(P['opp_fr_cool'] / OPP_DT), None, 0
                    lead= None
        if lead is not None:
            nl= n_line(lead['ds'])
            best= None
            pw= P['opp_fr_pass_w'] if fr and P['opp_fr_pass_w'] > 0 else P['opp_pass_w']
            if P['opp_slow_v'] > 0 and lead['vo'] < min(P['opp_slow_v'], 0.5*v):
                pw+= P['opp_slow_w']        # spec 0054
            # Once the line has moved, the side is kept (no swinging from one side to the other).
            sides= (O['side'],) if O['side'] != 0 and q*O['side'] > OPP_SIDE_LOCK else (1, -1)
            for sd in sides:
                # Target beside the car; at most to the edge (lim), if that still clears its best estimate.
                nt= clip(lead['hi'] + pw if sd > 0 else lead['lo'] - pw, -lim, lim)
                if (nt - lead['n'])*sd < wl:
                    continue
                blocked= False
                for c in cars:
                    if c is lead or c['ds'] < -P['opp_side_len'] or c['ds'] > lead['ds'] + OPP_PASS_AHEAD:
                        continue
                    if abs(c['ds']) <= P['opp_side_len']:   # alongside: between us and the target
                        blocked= (c['lo'] > y and c['lo'] < nt + sw) if sd > 0 else (c['hi'] < y and c['hi'] > nt - sw)
                    else:
                        blocked= not (c['hi'] < nt - wl or c['lo'] > nt + wl)
                    if blocked:
                        break
                if blocked:
                    continue
                cost= abs(nt - nl) - (OPP_SIDE_HYST if sd == O['side'] else 0.0)
                if at > 0.5:
                    # Spec 0047: simulate the overtake on this side; room all along the way beside the car.
                    r= at_eval(lead, sd, nt, nl)
                    if P['opp_sh_fit'] > 0.5 and r[3] is not None and \
                            (O['side'] == 0 or lead['ds'] > P['opp_at_commit']) and \
                            not opp_at_room(n_line, lim, sd, (lead['n'] - nl)*sd + wl, r[3], r[4]):
                        continue
                    cost+= P['opp_sh_rate']*(P['opp_at_t'] + 2.0 if r[1] is None else r[1])
                    if best is None or cost < best[0]:
                        at_r= r
                elif sh and P['opp_sh_fit'] > 0.5 and (O['side'] == 0 or lead['ds'] > P['opp_commit']) and \
                        not opp_sh_room(P, prof, n_line, lim, sd, (lead['n'] - nl)*sd + wl, lead):
                    continue        # spec 0046: no room beside it until we are past
                if best is None or cost < best[0]:
                    best= (cost, sd, nt)
            # Slow corner ahead: start / go on only if our tail passes its nose before it
            # (at the closing speed now); within opp_commit the overtake goes on anyway.
            d_slow, slow_done= opp_slow_dist(P, plan, dfs, speed, v_react), True
            stop= False
            if d_slow is not None and at <= 0.5 and (O['side'] == 0 or lead['ds'] > P['opp_commit']):
                need= v*(lead['ds'] + P['opp_len'] + P['opp_gap']) / max(0.5, lead['cl'] or 0.0)
                stop= need > d_slow
            if stop and qp_on and best is not None:
                # Spec 0043: the shifted line may still be faster through the corner than the car ahead.
                gain= opp_ql_gain(P, opp_ql_scan(P, G, dfs, q, best[2] - nl, lim, P['opp_ql_look'],
                                                 ql_slope), v, lead['vo'])
                ql_ok= gain >= lead['ds'] + P['opp_len'] + P['opp_gap'] + P['opp_ql_need']
                stop= not ql_ok
            if stop:
                best= None
            if at > 0.5:
                at_l= lead
                if best is None:
                    at_s= -1
            if at > 0.5 and best is not None and not at_r[5]:
                # Spec 0047: start / go on only with a chance.
                due= abs(best[2] - nl - q) / max(0.1, P['opp_sh_rate']) + P['opp_sh_t']
                gain, tp, tr= at_r[:3]
                if O['side'] != 0:
                    at_s= O.get('at_s', 1)
                    O['at_n']= O.get('at_n', 0) + 1
                    if lead['ds'] <= P['opp_at_commit'] or gain >= -P['opp_at_keep'] or \
                            (at_s == 3 and O['at_n'] < OPP_AT_XP_MIN):
                        O['lost']= 0
                    else:
                        O['lost']= O.get('lost', 0) + 1
                        if O['lost'] > OPP_AT_LOST:
                            best, stop, at_s= None, True, 0
                elif tr is not None and tr <= due and tp is not None and gain >= P['opp_at_need']:
                    at_s= 1
                elif P['opp_xp'] > 0 and lead['ds'] <= OPP_AT_XP_DS:
                    if 'xp' not in O:
                        O['xp']= random.Random(int(P['opp_xp_seed']))
                    if O['xp'].random() < P['opp_xp']*OPP_DT:
                        at_s= 3
                if at_s <= 0:
                    best, stop= None, True
                elif O['side'] == 0:
                    O['lost'], O['at_n'], O['at_s']= 0, 0, at_s
            elif sh and best is not None:
                # Spec 0046: not before the move is due (held back by the car: now).
                due= abs(best[2] - nl - q) / max(0.1, P['opp_sh_rate']) + P['opp_sh_t']
                if at > 0.5:
                    at_s= O['at_s']= 2      # spec 0047: a slow car
                if lead is lead_f and vlim*3.6 < v_react or lead['ds'] <= P['opp_commit']:
                    O['lost']= 0
                elif O['side'] == 0:
                    O['lost']= 0
                    if lead['tc'] > due:
                        best, stop= None, True
                elif lead['tc'] > OPP_SH_KEEP*due:
                    O['lost']= O.get('lost', 0) + 1
                    if O['lost'] > OPP_SH_LOST:
                        best, stop= None, True
                else:
                    O['lost']= 0
            if best is not None:
                side, q_t= best[1], best[2] - nl
                O['hold']= OPP_HOLD
            elif not stop and O['side'] != 0 and O.get('hold', 0) > 0:
                side, q_t= O['side'], O['qt']   # no side free for a moment: keep the target
                O['hold']-= 1
    O['side'], O['qt']= side, q_t
    if at > 0 and not offtrack:
        # Spec 0047: --log of the decision (opp_at <= 0.5: of the rule of spec 0046 with the simulation beside it).
        if at_l is None:
            for c in cars:
                if 0.0 < c['ds'] <= P['opp_pass_dist'] and (at_l is None or c['ds'] < at_l['ds']):
                    nl= n_line(c['ds'])
                    if c['hi'] >= nl - wl and c['lo'] <= nl + wl:
                        at_l= c
            if at_l is not None and not pl:
                at_s= 4 if side != 0 else 0
        if at_l is not None and at <= 0.5:
            nl= n_line(at_l['ds'])
            for sd in (1, -1) if side == 0 else (side,):
                nt= clip(at_l['hi'] + P['opp_pass_w'] if sd > 0 else at_l['lo'] - P['opp_pass_w'], -lim, lim)
                if (nt - at_l['n'])*sd >= wl:
                    r= at_eval(at_l, sd, nt, nl)
                    if at_r is None or r[0] > at_r[0]:
                        at_r= r
        if at_l is not None:
            if side == 0 and at_s > 0 and not pl:
                at_s= 0                 # (gave up this step)
            cv= (lambda x: '' if x is None else float(x))
            st['att_diag']= (
                (at_s,) + (('', '', '') if at_r is None else tuple(cv(x) for x in at_r[:3]))
                + (('', '', '') if corner is None else (corner[0], corner[1], corner[2]*3.6))
                + (at_l['n'], lim - at_l['hi'], at_l['lo'] + lim, at_l['vo']*3.6, '' if at_r is None else at_r[6],
                   O.get('np', 0)))
        else:
            st['att_diag']= ('',)*12 + (O.get('np', 0),)
    # 4. Cars alongside.
    lo_b, hi_b= -OPP_INF, OPP_INF
    if not offtrack:
        ahead= P['opp_side_len'] + v*OPP_SIDE_T
        for c in cars:
            if c['ds'] < -P['opp_side_len'] or c['ds'] > ahead:
                continue
            if pl and c['ds'] > P['opp_side_len'] and (c['cl'] is None or c['ds'] - P['opp_side_len'] > c['cl']*P['opp_pl_side_t']):
                continue                # spec 0055: ahead of us, not beside
            sx= sw                      # spec 0054: more room for a slow (spun) car / while moving toward it
            if P['opp_slow_v'] > 0 and c['vo'] < min(P['opp_slow_v'], 0.5*v):
                sx+= P['opp_slow_w']
            if c['lo'] > y + OPP_SIDE_SEP:
                n= c['lo'] - sx         # opp_side_vt only stops our approach (bound at most here), it does not push us away
                hi_b= min(hi_b, max(min(n, max(n - P['opp_side_vt']*max(0.0, vlat), y)), y - OPP_PUSH))
            elif c['hi'] < y - OPP_SIDE_SEP:
                n= c['hi'] + sx
                lo_b= max(lo_b, min(max(n, min(n + P['opp_side_vt']*max(0.0, -vlat), y)), y + OPP_PUSH))
        if hi_b < OPP_INF:
            hi_b= max(hi_b, min(-lim, y))
        if lo_b > -OPP_INF:
            lo_b= min(lo_b, max(lim, y))
        if lo_b > hi_b:
            lo_b= hi_b= 0.5*(lo_b + hi_b)
    side_l, side_r= hi_b < OPP_INF, lo_b > -OPP_INF     # a car alongside left / right
    if fr and P['opp_bnd_rate'] > 0:
        # Spec 0045 (D): the bounds follow at opp_bnd_rate (the interval of a car ahead flickers between
        # sides from step to step; the commanded line jumped by metres with it).
        sb= P['opp_bnd_rate']*OPP_DT
        n_a, n_b= n_q(0.0), n_q(OPP_FR_LD)
        hb= opp_bnd_move(O.get('hi_e'), hi_b, max(n_a, n_b), sb)
        lb= opp_bnd_move(O.get('lo_e'), -lo_b, max(-n_a, -n_b), sb)     # lower bound: mirrored
        if hb is not None and lb is not None and -lb > hb:
            hb= 0.5*(hb - lb)
            lb= -hb
        O['hi_e'], O['lo_e']= hb, lb
        hi_b, lo_b= OPP_INF if hb is None else hb, -OPP_INF if lb is None else -lb
    # 6. Opponent net (spec 0042): corrections of q_t and of the following limit, speed cap.
    nn= None
    if P['opp_nn'] > 0.5 and cars and not offtrack:
        if not slow_done:
            d_slow= opp_slow_dist(P, plan, dfs, speed, v_react)
        F= lead if lead is not None else lead_f
        if F is None:
            for c in cars:
                if 0.0 < c['ds'] <= P['opp_pass_dist'] and (F is None or c['ds'] < F['ds']):
                    F= c
        if F is not None:
            nmF= opp_shift(n_line(F['ds']), q, lim)
            fx= [math.exp(-max(0.0, F['ds']) / OPP_NN_DS),
                 0.0 if F['cl'] is None else clip(F['cl'] / 20.0, -2.0, 2.0),   # closing, 20 m/s = 1
                 clip((F['n'] - nmF) / 5.0, -2.0, 2.0),      # its lateral position from our path there
                 clip((lim - F['hi']) / 5.0, -1.0, 2.0),     # room left of it (to the edge limit)
                 clip((F['lo'] + lim) / 5.0, -1.0, 2.0)]     # room right of it
        else:
            fx= [0.0, 0.0, 0.0, 0.0, 0.0]
        k0, k1= 0.0, 0.0
        if plan is not None:
            k0= math.tanh(OPP_NN_K*map_interp(plan, plan['kappa'], dfs))
            k1= math.tanh(OPP_NN_K*map_interp(plan, plan['kappa'], dfs + OPP_NN_AHEAD))
        x= fx + [1.0 if side_l else 0.0,                        # car alongside left
                 1.0 if side_r else 0.0,                        # car alongside right
                 clip(speed / 300.0, 0.0, 1.5),
                 0.0 if d_slow is None else math.exp(-d_slow / OPP_NN_SLOW),
                 k0, k1, clip(tpos, -2.0, 2.0), clip(q / 5.0, -2.0, 2.0), clip(q_t / 5.0, -2.0, 2.0),
                 float(side),
                 0.5 if vlim is None else clip(vlim*3.6 / max(1.0, v_react), 0.0, 1.5) - 1.0]
        nn= opp_nn_forward(P, x)
        if nn[0] != 0.0:
            # The target position (at the lead car, else here) stays within the edge limit.
            nlF= n_line(F['ds'] if F is not None else 0.0)
            q_t= clip(q_t + OPP_NN_DQ*nn[0], -lim - nlF, lim - nlF)
        if vlim is not None and nn[1] != 0.0:
            vo= lead_f['vo']
            vlim= max(0.0, vo + math.exp(OPP_NN_VK*nn[1])*(vlim - vo))
    rate= max(0.0, P['opp_q_rate'])
    if P['opp_q_v0'] > 0 and abs(q_t) < abs(q) and speed > P['opp_q_v0']:
        rate*= P['opp_q_v0'] / speed    # spec 0043: way back to the line, slower at speed
    if fr and P['opp_fr_back'] > 0 and q_t == 0.0:
        rate= P['opp_fr_back']          # spec 0045 (C): way back to the line
    elif fr and P['opp_fr_q_rate'] > 0 and q_t != 0.0:
        rate= P['opp_fr_q_rate']
    acc= P['opp_q_acc']
    if sh:                              # spec 0046
        rate, acc= max(0.1, P['opp_sh_rate'] if q_t != 0.0 else P['opp_sh_back']), P['opp_sh_acc']
        if at > 0.5:
            acc= at_acc                 # spec 0047
            if at_dir and q_t != q and (q_t - q)*q >= 0.0:
                acc= acc_side[1 if q_t > q else -1]     # spec 0048: away from the line (back to it: at_acc)
    step= rate*OPP_DT
    e= q_t - q
    if acc > 0:
        # Spec 0043: the rate of the offset changes by at most opp_q_acc (no step in the lateral speed).
        qv= O.get('qv', 0.0)
        want= clip(math.copysign(math.sqrt(2.0*acc*abs(e)), e), -rate, rate)
        qv= clip(want, qv - acc*OPP_DT, qv + acc*OPP_DT)
        dq= qv*OPP_DT
        if (e >= 0.0 and dq >= e) or (e <= 0.0 and dq <= e):
            dq, qv= e, 0.0      # target reached
    else:
        dq= clip(e, -step, step)
        qv= 0.0
    if (dq > 0 and side_l) or (dq < 0 and side_r):
        dq, qv= 0.0, 0.0        # no move toward a car alongside
    q+= dq
    O['q']= q
    if acc > 0:
        O['qv']= qv
    if sh:
        # Spec 0046: the offset ahead, shrinking before the edge (from here on for the steering and (Q)).
        off= O['off']= (OppOffset(P, G, dfs, o_line, blend, lim, q, q_t, abs(qv) / max(v, OPP_QL_VMIN), v,
                                  PATH_CHK_AHEAD if v > 50.0 else 8.0*v + 60.0)
                        if q != 0.0 or q_t != 0.0 else None)
    if ql_on and (q != 0.0 or q_t != 0.0 or lo_b > -OPP_INF or hi_b < OPP_INF) and not offtrack:
        # Spec 0043 (Q): speed for the line shifted by the predicted offset (and kept off cars alongside),
        # braking distance ahead.
        look= min(PATH_CHK_AHEAD, v*max(0.0, P['opp_ql_t']) + v*v / (2.0*opp_ql_brake(P, 0.0)) + 2.0*G['h'])
        ql_cap= opp_ql_cap(P, opp_ql_scan(P, G, dfs, q, q_t, lim, look, rate / max(v, OPP_QL_VMIN), lo_b, hi_b,
                                          v*OPP_QL_SIDE_T, off), v)
    lead_d= lead if lead is not None else lead_f
    st['opp_diag']= (len(cars), '' if lead_d is None else lead_d['ds'],
                     '' if lead_d is None or lead_d['cl'] is None else lead_d['cl'],
                     '' if vlim is None else vlim*3.6, q, q_t,
                     '' if lo_b <= -OPP_INF else lo_b, '' if hi_b >= OPP_INF else hi_b)
    adj= None
    if q != 0.0 or lo_b > -OPP_INF or hi_b < OPP_INF:
        adj= (q, lo_b, hi_b, lim, hw, off)
    vl= None if vlim is None else vlim*3.6
    if nn is not None:
        st['opp_diag']+= tuple(nn)
        if nn[2] < 0.0:
            cap= max(0.0, v_react)*math.exp(OPP_NN_VS*nn[2])
            vl= cap if vl is None else min(vl, cap)
    else:
        st['opp_diag']+= ('', '', '')
    if ql_cap is not None:
        vl= ql_cap if vl is None else min(vl, ql_cap)
    st['opp_diag']+= ('' if ql_cap is None else ql_cap, '' if ql_ok is None else int(ql_ok))
    if fr_tc and lead_d is not None and lead_d['rho'] is not None:
        st['opp_diag']+= (min(lead_d['tc'], 999.0), lead_d['rho'])     # spec 0045
    return adj, vl

def jam_step(st, P, S):
    '''Spec 0053: a slow car with another one right at its nose must not push it. Turned round (|angle| >
    stuck_angle) both cars push, the speed keeps crossing stuck_speed, the stuck counter starts again and again and
    the damage grows to retirement; pointing along the track the car can stay behind a standing one for good. Counts
    such steps (one back per step without); after jam_steps (turned) / jam_wait (not turned) of them backs off
    (st['reverse']) until the car is jam_clear away, at most jam_rev steps. No backing into a car right behind: with
    cars on both sides wait jam_wait steps without pushing, then back off all the same. Returns True to wait.'''
    o= S.get('opponents')
    if type(o) is not list or len(o) != OPP_SECTORS:
        return False
    front, rear= min(o[14:22]), min(o[0:4] + o[32:36])      # +-40 deg ahead / behind
    J= st.setdefault('jam', {'n': 0, 'box': 0, 'rev': 0, 'still': 0, 'd0': 0.0})     # steps counted / waited,
                                        # backing off (1, 2 = whatever is behind), steps without progress from d0
    if st['reverse'] > 0:
        if rear < P['jam_dist'] and J['rev'] < 2:
            st['reverse'], J['rev']= 0, 0       # a car right behind: stop backing
        elif J['rev'] and front > P['jam_clear']:
            st['reverse'], J['rev']= 0, 0
        return False
    J['rev']= 0
    dr= S.get('distRaced', 0.0)
    if abs(dr - J['d0']) < 3.0 and dr > 5.0:
        # No progress, turned or not (nose at a wall): the stuck rule needs a turned car standing without a break.
        J['still']+= 1
        if J['still'] > 2*int(P['stuck_steps']):
            J['still']= J['n']= J['box']= st['stuck']= 0
            st['reverse']= int(P['reverse_steps'])
            return False
    else:
        J['still'], J['d0']= 0, dr
    turned= abs(S['angle']) > P['stuck_angle']
    if front >= P['jam_dist'] or abs(S['speedX']) >= P['jam_speed']*(1.0 if turned else 0.5):
        J['n'], J['box']= max(0, J['n'] - 1), 0
        return False
    J['n']+= 1
    if J['n'] <= int(P['jam_steps'] if turned else P['jam_wait']):
        return False
    if rear < P['jam_dist'] and J['box'] < int(P['jam_wait']):
        J['box']+= 1
        return True
    st['reverse'], J['rev']= int(P['jam_rev']), 1 if rear >= P['jam_dist'] else 2
    J['n']= J['box']= st['stuck']= 0
    return False

def drive_example(c, params=None):
    '''Rule-based driver (spec 0008): target speed from the range finders
    (braking-distance physics), proportional throttle/brake with ABS and
    traction control, steering from angle/trackPos, rpm-based gears,
    off-track and stuck recovery. All tunables come from `params`
    (default: c.params, set by --params, or DEFAULT_PARAMS).'''
    S,R= c.S.d,c.R.d
    P= params if params is not None else getattr(c, 'params', DEFAULT_PARAMS)
    st= c.__dict__.setdefault('_drive_state', {'stuck': 0, 'reverse': 0})
    speed= S['speedX']          # km/h
    angle= S['angle']           # rad, > 0 -> track axis is to the left
    tpos= S['trackPos']         # > 0 -> left of the centre line
    track= S['track']           # 19 range finders, m (-1 when off track)
    wsv= S['wheelSpinVel']      # rad/s: FR, FL, RR, RL
    learning= P['learn_down'] > 0
    map_on= P['map_on'] > 0.5
    if learning or map_on:      # spec 0044: damage from contacts is no event of the learning below
        contact_observe(st, P, S)
    if P['learn_rival'] > 0.5 or P['off_soft'] > 0:
        rival_observe(st, P, S)     # spec 0047
    if learning:               # spec 0020: lap / bad-event bookkeeping
        learn_observe(st, P, S, st['reverse'] > 0)
    if map_on:                  # spec 0026: track map, grip factors, plan per lap
        if P['map_tune_solo'] > 0.5 and P['map_db'] > 1.5 and P['map_tune'] > 0:
            solo_observe(st, P, S)  # spec 0059
        map_observe(st, P, S, st['reverse'] > 0)
    if 'diag' in st:            # spec 0027: --log diagnostics of this step only
        st['diag']= None
    if 'opp_diag' in st:        # spec 0041: likewise
        st['opp_diag']= None
    if 'att_diag' in st:        # spec 0047: likewise
        st['att_diag']= None

    # -- Stuck detection -> drive in reverse for a while --
    if st['reverse'] <= 0:
        if abs(speed) < P['stuck_speed'] and abs(angle) > P['stuck_angle']:
            st['stuck']+= 1
        else:
            st['stuck']= 0
        if st['stuck'] > int(P['stuck_steps']):
            st['stuck']= 0
            st['reverse']= int(P['reverse_steps'])
    if P['jam_steps'] > 0:      # spec 0053
        hold= jam_step(st, P, S)
        if hold:                # blocked in front and behind: wait without pushing
            R['gear'], R['steer'], R['accel'], R['brake']= 1, 0, 0, 0.3
            st['brake_prev'], st['tcs_a']= 0.0, None
            return
    if st['reverse'] > 0:
        st['reverse']-= 1
        R['gear']= -1
        R['steer']= clip(-P['reverse_steer_gain'] * angle, -1, 1)
        R['accel']= clip(P['reverse_accel'], 0, 1)
        R['brake']= 0
        st['brake_prev']= 0.0
        st['tcs_a']= None
        return

    # -- Target speed from the free distance ahead --
    mid= len(track) // 2
    k= int(clip(round(P['ahead_halfwidth']), 0, mid))
    d_ahead= max(track[mid-k:mid+k+1])
    ray_deg= 0.0  # Direction of the longest ray (ties -> closest to straight ahead).
    if len(track) == len(TRACK_SENSOR_ANGLES):
        i_long= max(range(len(track)),
                    key=lambda i: (track[i], -abs(TRACK_SENSOR_ANGLES[i])))
        ray_deg= TRACK_SENSOR_ANGLES[i_long]
    v_c= P['v_corner'] / 3.6                       # m/s
    line_on= P['line_out'] != 0 or P['line_in'] != 0 or P['line_exit'] != 0
    r= None
    if P['corner_k'] > 0 or line_on or map_on:
        # Spec 0020: corner speed from the estimated radius instead of v_corner
        # (no curved edge in view -> keep v_corner). Spec 0024: r also gates the line.
        # Spec 0026: the map needs the track width estimate.
        width= st.get('track_width', TRACK_WIDTH_DEFAULT)
        r, w= corner_radius(track, angle, width)
        if w is not None:
            st['track_width']= width + TRACK_WIDTH_RATE*(w - width)
        if r is not None and P['corner_k'] > 0:
            v_c= clip(3.6*math.sqrt(P['corner_k']*r) + P['corner_offset'],
                      P['v_min'], P['v_max']) / 3.6
    v2= braking_speed(v_c, max(0.0, d_ahead - P['dist_margin']), P['decel'],
                      P['decel_low'], P['decel_ref_speed'] / 3.6)
    v_target= math.sqrt(max(0.0, v2)) * 3.6        # km/h
    v_target-= P['curv_speed_gain'] * abs(ray_deg)
    plan= map_valid(st, S) if map_on else None
    if plan is not None and st.get('rival', 0) > 0 and plan.get('alt') is not None:
        plan= plan['alt']           # spec 0049: line shifted for another car -> speeds without the corrections
    if P['off_back'] > 0 and 'opp' in st:
        # Spec 0054: turned round by more than spin_angle -> no off_soft until driving on the track again.
        if abs(angle) > P['spin_angle']:
            st['spun']= True
        elif st.get('spun') and abs(tpos) < 1.0 and abs(angle) < P['off_angle'] and speed > OFF_BACK_V:
            st['spun']= False
    soft= off_soft_plan(st, P, S) if map_on and abs(tpos) > 1.0 and P['off_soft'] > 0 and not st.get('spun') else None    # spec 0047
    if 'off_mode' in st or soft is not None:
        st['off_mode']= int(soft is not None)
    if soft is not None:
        # Spec 0047: harmless trip over the edge -> planned line and speed (with a margin) as on the track.
        plan= soft.get('alt') or soft
        v_plan= map_interp(plan, plan['v'], S.get('distFromStart', 0.0) + P['map_lead'])
        v_plan= min(v_plan, map_interp(plan, plan['v'], S.get('distFromStart', 0.0) + P['map_lead']
                                       + max(0.0, speed) / 3.6*max(0.0, P['path_brake_t'])))
        v_chk= path_check_speed(P, plan, S.get('distFromStart', 0.0), speed) if P['path_chk_b'] > 0 else None
        v_target= (v_plan if v_chk is None else min(v_plan, v_chk)) * P['off_k'] * max(
            0.2, 1.0 - P['off_kd']*(abs(tpos) - 1.0)*0.5*plan['path']['w'])
    elif plan is not None:
        # Spec 0026: the planned speed replaces the reactive target, but may
        # exceed it by at most map_margin (something unexpected in view).
        v_plan= map_interp(plan, plan['v'], S.get('distFromStart', 0.0) + P['map_lead'])
        if plan['path'] is not None and P['path_brake_t'] > 0:
            # Spec 0029: also the plan v*path_brake_t ahead (brake earlier, not accelerate earlier).
            v_plan= min(v_plan, map_interp(plan, plan['v'], S.get('distFromStart', 0.0) + P['map_lead']
                                           + max(0.0, speed) / 3.6*P['path_brake_t']))
        below= P['map_below']
        if plan.get('alt') is not None and tune_on(st, P):
            # Spec 0050: a corrected plan may also be much slower than the reactive target ('below' of the entry);
            # plan['alt'] is missing in the speeds for a shifted line (above): there as in spec 0048.
            e= MAPTUNE[st['mapdb']['track']]
            if st['mapdb'].get('solo'):
                e= e['solo']        # spec 0059
            if e['below'] is not None:
                below= max(below, e['below'])
        v_target= clip(v_plan, v_target - below, v_target + P['map_margin'])
        # A corner seen now that is tighter than the map says: brake for it.
        v_live= map_live_speed(st, P, plan, S.get('distFromStart', 0.0))
        if v_live is not None:
            v_target= min(v_target, v_live)
        if plan['path'] is not None and P['path_chk_b'] > 0:
            # Spec 0029: brake in time for the slow points of the plan (overrides the reactive floor).
            v_chk= path_check_speed(P, plan, S.get('distFromStart', 0.0), speed)
            if v_chk is not None:
                v_target= min(v_target, v_chk)
    if learning and soft is None:
        # Spec 0020: respect the speed caps learned on earlier laps.
        v_learn= learn_speed(st, P, S.get('distFromStart', 0.0))
        if v_learn is not None:
            if P['learn_plan_w'] < 1.0 and plan is not None and plan['path'] is not None:
                # Spec 0032: on the planned line the learned cap acts with weight learn_plan_w.
                if v_learn < v_target:
                    v_target-= max(0.0, P['learn_plan_w'])*(v_target - v_learn)
            else:
                v_target= min(v_target, v_learn)
    if plan is not None and (P['map_vert_a'] > 0 or P['map_vert_crest'] > 0):
        # Spec 0032: sags / crests of the recognised track ahead.
        v_vert= map_vert_speed(st, P, S.get('distFromStart', 0.0))
        if v_vert is not None:
            v_target= min(v_target, v_vert)
    if plan is not None and P['own_vert'] > 0.5 and not plan.get('db') and st['map'].get('vert'):
        # Spec 0052: sags / crests of the own vertical profile (plan from the own map).
        v_vert= vert_cap_speed(st['map']['vert'], P, S.get('distFromStart', 0.0))
        if v_vert is not None:
            v_target= min(v_target, v_vert)
    v_target= clip(v_target, P['v_min'], P['v_max'])
    offtrack= abs(tpos) > 1.0
    if offtrack and soft is None:
        v_target= min(v_target, P['offtrack_speed'])
    if P['spin_vmax'] > 0 and abs(angle) > P['spin_angle']:
        v_target= min(v_target, P['spin_vmax'])     # spec 0048: turning back after a spin
    # Wall guard (spec 0019): near the edge and still moving outward -> slow
    # down below the current speed and steer back toward the centre.
    edge_s= 0.0
    if (not offtrack and P['edge_pos'] < 1.0 and abs(tpos) > P['edge_pos']
            and outward_speed(speed, S.get('speedY', 0.0), angle, tpos) > 0):
        edge_s= (abs(tpos) - P['edge_pos']) / (1.0 - P['edge_pos'])
        if P['edge_vmin'] > 0:
            v_target= min(v_target, max(P['edge_vmin'], speed - P['edge_speed_drop']*edge_s))    # spec 0048
        else:
            v_target= min(v_target, speed - P['edge_speed_drop']*edge_s)

    # -- Steering --
    pos_gain= P['offtrack_pos_gain'] if offtrack else P['steer_pos_gain']
    if offtrack and st.get('spun'):
        x= (abs(tpos) - 1.0)*0.5*st.get('track_width', TRACK_WIDTH_DEFAULT)     # spec 0054: m beyond the edge
        pos_gain*= 1.0 + (P['off_back'] - 1.0)*clip((x - OFF_BACK_D0) / (OFF_BACK_D1 - OFF_BACK_D0), 0.0, 1.0)
    line_pos= 0.0               # spec 0024: lateral target, 0 = centre line
    map_pos= None               # spec 0026: line from the map (laps 2+)
    if plan is not None:
        map_pos= map_line_pos(st, P, plan, S.get('distFromStart', 0.0))
    if map_pos is not None:
        line_pos= map_pos
    elif line_on and not offtrack:
        line_pos= racing_line(st, P, track, angle, tpos, r,
                              st.get('track_width', TRACK_WIDTH_DEFAULT), speed)
    opp_adj, opp_vlim= None, None   # spec 0041: line adjustment / speed limit from opponents
    if P['opp_on'] > 0.5:
        opp_adj, opp_vlim= opp_step(st, P, S, plan, line_pos, speed, v_target, offtrack)
        if opp_adj is not None:
            line_pos= opp_line(opp_adj, line_pos*opp_adj[4]) / opp_adj[4]
    steer= P['steer_angle_gain']*angle - pos_gain*(tpos - line_pos)
    if not offtrack:
        # Negative sensor angle = left, positive steer = left.
        steer-= P['steer_ray_gain'] * math.radians(ray_deg)
    on_path= None               # spec 0027: (steer, planned curvature) while following the line
    if plan is not None and plan['path'] is not None:
        # Spec 0027: follow the planned line (None -> keep the reactive steer).
        on_path= path_steer(P, plan['path'], st.setdefault('path', {'G': None, 'o': 0.0}),
                            S.get('distFromStart', 0.0), tpos, angle, speed, opp_adj)
        if on_path is not None:
            steer= on_path[0]
            # --log diagnostics (TelemetryLogger.PATH_COLUMNS)
            st['diag']= (1,) + st['path']['diag'] + (v_plan, on_path[1])
        else:
            st['diag']= (0,)
    elif 'path' in st:
        st['path']['G']= None   # not following now: next time the line starts at the car
        st['diag']= (0,)
    if edge_s > 0:
        # Toward the centre: trackPos > 0 (left) -> steer right (< 0).
        steer-= math.copysign(P['edge_steer_gain']*edge_s, tpos)
    R['steer']= clip(steer, -1, 1)
    # Steer lock (spec 0023): the wanted steer is beyond what the car can do
    # (front tyres saturated / understeer) -> slow down below the current speed.
    if (P['steer_sat_drop'] > 0 and not offtrack and speed > SLIP_MIN_SPEED
            and abs(steer) > P['steer_sat']):
        v_target= min(v_target, max(SLIP_MIN_SPEED,
                                    speed - P['steer_sat_drop']*(abs(steer) - P['steer_sat'])))
    if on_path is not None and P['path_err_drop'] > 0 and speed > SLIP_MIN_SPEED:
        # Spec 0029: the car is losing the line -> slow down before the steer saturates.
        _, e_lat, e_head, _= st['path']['diag']
        ep= e_lat + speed / 3.6*math.sin(e_head)*P['path_err_t']
        if abs(on_path[1]) >= PATH_IN_KMIN and ep*on_path[1] > 0:
            ep*= P['path_err_in']   # inside of the planned curve (left of the line in a left turn)
        over= abs(ep) - P['path_err_slow']
        if over > 0:
            v_target= min(v_target, max(SLIP_MIN_SPEED, speed - P['path_err_drop']*over))
    if (on_path is not None and opp_adj is not None and not offtrack and P['opp_at'] > 0.5 and P['opp_err_drop'] > 0
            and abs(on_path[1]) >= PATH_IN_KMIN and speed > SLIP_MIN_SPEED):
        # Spec 0047: pushed wide on the shifted line in a corner -> slow down (no such slowdown on our own line).
        over= -st['path']['diag'][1]*math.copysign(1.0, on_path[1]) - P['opp_err_slow']
        if over > 0:
            v_target= min(v_target, max(SLIP_MIN_SPEED, speed - P['opp_err_drop']*over))
    if opp_vlim is not None:
        v_target= min(v_target, opp_vlim)   # spec 0041: stop in time behind a car in our lane
    if on_path is not None and st.get('diag') is not None:
        st['diag']+= (v_target,)   # spec 0029: final target speed in --log

    # -- Throttle / brake --
    err= v_target - speed
    if err < -P['brake_hyst']:
        accel= 0.0
        brake= clip(P['brake_gain'] * (-err), 0, 1)
    else:
        accel= clip(P['accel_gain'] * (err + P['brake_hyst']), 0, 1)
        brake= 0.0
    v_ms= speed / 3.6
    rf, rr= P['wheel_radius_front'], P['wheel_radius_rear']
    # ABS: wheel slower than the car -> locking -> release brake.
    if brake > 0 and speed > max(P['abs_min_speed'], 1.0):
        radii= [rf, rf, rr, rr]
        slip= max([(v_ms - wsv[i]*radii[i]) / v_ms for i in range(4)])
        if slip > P['abs_slip']:
            brake*= clip(1 - P['abs_gain']*(slip - P['abs_slip']), 0, 1)
    # TCS: driven (rear) wheels faster than the car -> cut throttle.
    tcs_cut= False
    if accel > 0 and speed > max(P['tcs_min_speed'], 1.0):
        slip= ((wsv[2] + wsv[3]) / 2 * rr - v_ms) / v_ms
        tcs_lim= P['tcs_slip']
        if P['tcs_lat'] > 0:
            # Spec 0053: the tyre force depends on the total slip sqrt(sx^2 + sy^2): sideways slip of the rear
            # axle (yaw rate of the planned curve) leaves less for the drive.
            sy= P['tcs_lat']*(S.get('speedY', 0.0) / 3.6 / v_ms - (PATH_REAR*on_path[1] if on_path is not None else 0.0))
            tcs_lim= max(min(P['tcs_lat_min'], tcs_lim), math.sqrt(max(0.0, tcs_lim*tcs_lim - sy*sy)))
        if slip > tcs_lim:
            accel*= clip(1 - P['tcs_gain']*(slip - tcs_lim), 0, 1)
            tcs_cut= True
    if P['tcs_rate'] < 1.0:
        # Spec 0036: after a TCS cut the throttle comes back by at most tcs_rate per step
        # (st['tcs_a'] = throttle of the last step while ramping, None = no limit).
        ta= st.get('tcs_a')
        if ta is not None and accel > ta + P['tcs_rate']:
            accel= max(0.0, ta + P['tcs_rate'])
            st['tcs_a']= accel
        else:
            st['tcs_a']= accel if tcs_cut else None
    if on_path is not None and accel > 0 and P['path_exit'] > 0:
        # Spec 0027: friction ellipse on the throttle - the lateral grip used on the
        # planned curve (r = v^2*|kp| / path_alat()) leaves sqrt(1 - r^2) for traction.
        r_lat= min(1.0, v_ms*v_ms*abs(on_path[1]) / max(path_alat(P, v_ms, 1.0), 1e-6))
        accel*= clip(1 - P['path_exit']*(1 - math.sqrt(1 - r_lat*r_lat)), 0, 1)
    # Slip control (spec 0023): the car slides sideways (body slip angle beta
    # over slip_beta) -> less throttle and less brake to give the tyres back
    # lateral grip. slip_beta >= 90 never fires.
    if P['slip_beta'] < 90.0 and (accel > 0 or brake > 0):
        beta= slip_angle_deg(speed, S.get('speedY', 0.0))
        if beta is not None and abs(beta) > P['slip_beta']:
            over= abs(beta) - P['slip_beta']
            accel*= clip(1 - P['slip_accel_gain']*over, 0, 1)
            brake*= clip(1 - P['slip_brake_gain']*over, 0, 1)
    # High-speed brake smoothing (spec 0019): cap and rate-limit the rise.
    if brake > 0 and speed > P['brake_smooth_speed']:
        brake= min(brake, P['brake_max_hs'],
                   st.get('brake_prev', 0.0) + P['brake_rate_max'])
    if soft is not None:
        accel= min(accel, P['off_acc'])     # spec 0047
    st['brake_prev']= brake
    R['accel']= accel
    R['brake']= brake

    # -- Automatic transmission by rpm --
    gear= int(S['gear'])
    rpm= S['rpm']
    gear_max= int(clip(round(P['gear_max']), 1, 6))
    # Learn rpm / rear-wheel speed for the current gear (spec 0017).
    ratios= st.setdefault('gear_ratio', {})
    if gear == st.get('gear_prev'):
        st['gear_steps']= st.get('gear_steps', 0) + 1
    else:
        st['gear_steps']= 0
    st['gear_prev']= gear
    omega_r= (wsv[2] + wsv[3]) / 2   # rad/s, rear (driven) wheels
    # rpm / wheel speed stays valid under wheelspin (engine and wheels are coupled);
    # only right after a shift (clutch slipping) it is not, hence GEAR_LEARN_MIN_STEPS;
    # under braking near-locked wheels let the engine sit at idle, hence brake == 0.
    if (gear >= 1 and st['gear_steps'] >= GEAR_LEARN_MIN_STEPS and brake == 0
            and speed > GEAR_LEARN_MIN_SPEED and omega_r > 1.0):
        sample= rpm / omega_r
        old= ratios.get(gear)
        ratios[gear]= sample if old is None else old + GEAR_LEARN_RATE*(sample - old)
    omega_car= max(v_ms, 0.0) / rr   # rad/s the rear wheels would have without slip
    upper= ratios.get(gear + 1)
    if gear < 1:
        gear= 1
    elif (rpm > P['gear_up_rpm'] and gear < gear_max
            and (upper is None or omega_car * upper >= P['gear_down_rpm'])):
        # Up unless the next gear would be below the downshift rpm (wheelspin in this
        # gear inflates rpm; unknown ratio -> allow, the shift then teaches it).
        gear+= 1
    elif rpm < P['gear_down_rpm'] and gear > 1:
        # Down only if the lower gear would not be above the upshift rpm
        # (unknown ratio -> allow, the shift then teaches it).
        lower= ratios.get(gear - 1)
        if lower is None or omega_car * lower < P['gear_up_rpm'] - GEAR_DOWN_MARGIN_RPM:
            gear-= 1
    R['gear']= min(gear, gear_max)
    return

class Perturb():
    '''Spec 0038: test conditions for the robustness evaluation (fitness.py --perturb):
    sensor noise (drive_example() sees noisy sensors, the log keeps the true ones), a
    delayed / repeated action (server timeouts), a steering gain error, client stalls
    (real timeouts, not deterministic: wall clock). Built from the
    JSON object in the environment variable PERTURB_ENV; perturb_from_env() returns None
    when it is not set, and the driver is then exactly as before.'''
    def __init__(self, spec):
        if not isinstance(spec, dict):
            raise ValueError('%s must hold a JSON object' % PERTURB_ENV)
        unknown= sorted(set(spec) - set(PERTURB_KEYS))
        if unknown:
            raise ValueError('unknown %s key(s): %s (known: %s)' % (
                PERTURB_ENV, ', '.join(unknown), ', '.join(sorted(PERTURB_KEYS))))
        self.p= dict(PERTURB_KEYS)
        for k, v in spec.items():
            if isinstance(v, bool) or not isinstance(v, (int, float)):
                raise ValueError('%s key %s must be a number, got %r' % (PERTURB_ENV, k, v))
            self.p[k]= v
        self.rng= random.Random(int(self.p['seed']))
        self.step= 0            # sensor packets seen (= --log rows)
        self.lag= 0             # current delay of the sent action, steps
        self.msgs= []           # computed action messages, newest last
        self.last= None         # last message sent
        self.lag_events= 0
        self.stalls= 0
        self.hold= 0            # steps of the current hold still to go
        self.holds= 0

    def sense(self, S):
        '''Noisy copy of the server state dict (S itself if there is no noise).'''
        p= self.p
        if not (p['noise_angle'] > 0 or p['noise_tpos'] > 0 or p['noise_speed'] > 0 or p['noise_track'] > 0):
            return S
        g= self.rng.gauss
        N= dict(S)
        if p['noise_angle'] > 0 and 'angle' in N:
            N['angle']= N['angle'] + g(0.0, p['noise_angle'])
        if p['noise_tpos'] > 0 and 'trackPos' in N:
            N['trackPos']= N['trackPos'] + g(0.0, p['noise_tpos'])
        if p['noise_speed'] > 0:
            for k in ('speedX', 'speedY'):
                if k in N:
                    N[k]= N[k] + g(0.0, p['noise_speed'])
        if p['noise_track'] > 0 and type(N.get('track')) is list:
            N['track']= [x*g(1.0, p['noise_track']) if x >= 0 else x for x in N['track']]
        return N

    def respond(self, C, resync=False, skip=False):
        '''Send the action of this step (C.R) with the configured delay / timeouts / steer gain /
        stalls; resync -> client_resync (spec 0038): no answer if newer sensors are waiting.
        skip -> echo_resync (spec 0046) leaves this answer out: the server reads the oldest one of the
        simulated queue, the delay gets a step shorter.
        Returns False if the answer was not sent because of resync.'''
        if not C.so:
            return True
        p= self.p
        R= C.R.d
        steer= R['steer']
        if p['steer_scale'] != 1.0:
            R['steer']= clip(steer*p['steer_scale'], -1, 1)
        self.msgs.append(repr(C.R))
        R['steer']= steer
        repeat= False
        if p['delay'] > 0 and self.step == int(p['delay_from']):
            self.lag+= int(p['delay'])
            repeat= True
        if p['lag_p'] > 0 and self.rng.random() < p['lag_p'] and self.lag < int(p['lag_max']):
            self.lag+= 1
            self.lag_events+= 1
            repeat= True
        if self.hold > 0:
            self.hold-= 1
            repeat= True
        elif p['hold_p'] > 0 and self.rng.random() < p['hold_p'] and int(p['hold_n']) > 0:
            self.hold= int(p['hold_n']) - 1
            self.holds+= 1
            repeat= True
        keep= self.lag + 1
        if len(self.msgs) > keep:
            del self.msgs[:-keep]
        if repeat and self.last is not None:
            msg= self.last      # timeout: the server keeps the previous action
        else:
            msg= self.msgs[0] if len(self.msgs) > self.lag else self.last or self.msgs[0]
        if (int(p['stall_at']) == self.step
                or (p['stall_p'] > 0 and self.rng.random() < p['stall_p'])):
            self.stalls+= 1
            time.sleep(max(0.0, p['stall_s']))
        self.step+= 1
        if skip:
            if self.lag == 0:
                return True         # nothing queued: the server times out and repeats the last action
            self.lag-= 1
            self.msgs.pop()         # the answer left out never reaches the queue
        if resync and server_waiting(C):
            return False
        self.last= msg
        try:
            C.so.sendto(msg.encode(), (C.host, C.port))
        except socket.error as emsg:
            print('Error sending to server: %s' % (emsg,))
            sys.exit(-1)
        return True

class EchoSync():
    '''Spec 0046 (echo_resync): finds a lasting delay of the answers from the gear echo and tells which
    answers to leave out. A gear commanded with the answer to sensors k is in sensors k+1; with d old
    answers waiting in the server's queue it is in k+1+d. The server reads one answer per step, so d
    answers not sent empty the queue (no timeout: it still has an old answer to read on those steps).'''
    def __init__(self):
        self.gear= None         # gear of the last answer sent, None = unknown
        self.want= None         # gear of a shift waited for
        self.age= 0             # steps since that command
        self.quiet= 0           # answers sent since the last change of the commanded gear
        self.skip= 0            # answers still to leave out
        self.fails= 0           # re-syncs since the last shift on time
        self.count= 0           # re-syncs done
        self.skipped= 0         # answers left out

    def sensors(self, gear):
        '''New sensor packet with this gear: True -> do not send the answer to it.'''
        if self.want is not None:
            self.age+= 1
            if gear == self.want:
                late= self.age - 1
                self.want= None
                if late == 0:
                    self.fails= 0
                elif self.fails < ECHO_FAILS:
                    self.fails+= 1
                    self.count+= 1
                    self.skip= late
            elif self.age > ECHO_LOOK:
                self.want= None
        if self.skip > 0:
            self.skip-= 1
            self.skipped+= 1
            return True
        return False

    def answer(self, gear_now, gear_cmd, sent):
        '''The answer of this step: gear in the sensors, gear commanded, sent or not.'''
        if not sent:
            self.gear= self.want= None      # the server repeats / reads an older one: wait for the next shift
            return
        self.quiet+= 1
        if self.gear is not None and gear_cmd != self.gear:
            # Only single shifts count: in a crash several follow each other and the gearbox skips steps.
            self.want= gear_cmd if self.quiet > ECHO_QUIET and gear_cmd != gear_now else None
            self.age= self.quiet= 0
        self.gear= gear_cmd

def server_waiting(C):
    '''Spec 0038: True if a newer packet from the server is already waiting (the server timed out
    on this step's answer, see client_resync).'''
    try:
        return bool(select.select([C.so], [], [], 0)[0])
    except (OSError, ValueError):
        return False

def early_params():
    '''Spec 0052: the driver params of the command line (-P / --params) before the Client exists, to know which
    data files to read; DEFAULT_PARAMS if none or unreadable (the Client reports the error).'''
    path= None
    argv= sys.argv[1:]
    for i, a in enumerate(argv):
        if a in ('-P', '--params') and i + 1 < len(argv):
            path= argv[i + 1]
        elif a.startswith('--params='):
            path= a[len('--params='):]
        elif a.startswith('-P') and len(a) > 2:
            path= a[2:]
    if path is None:
        return dict(DEFAULT_PARAMS)
    try:
        return load_params(path)
    except ValueError:
        return dict(DEFAULT_PARAMS)

def perturb_from_env():
    '''Spec 0038: Perturb from PERTURB_ENV, or None (not set / empty).'''
    text= os.environ.get(PERTURB_ENV, '').strip()
    if not text:
        return None
    try:
        return Perturb(json.loads(text))
    except ValueError as why:
        print('Error: %s' % why)
        sys.exit(-1)

# ================ MAIN ================
def main():
    """Run the team driver. Also called by torcs_jm_par.py (official entry point)."""
    # Spec 0030: read the track map database before connecting (not during the race:
    # a slow step makes the server time out). Missing file -> {} (driver as before).
    # Spec 0052: only if the params use them (map_db 0: no file under maps/ is opened).
    P0= early_params()
    if P0['map_on'] > 0.5 and P0['map_db'] > 0.5:
        mapdb_load()
        if P0['map_tune'] > 0:
            maptune_load()      # spec 0049
    C= Client() # Port from -p/--port (default 3001); Client(p=3001) overrode -p.
    params_src= C.paramsFile if C.paramsFile else 'defaults'
    print('params (%s): %s' % (params_src, json.dumps(C.params, sort_keys=True)))
    if C.params['map_on'] > 0.5 and C.params['map_db'] > 0.5:
        print('track map database: %d tracks (%s)' % (len(MAPDB), MAPDB_FILE))
        if C.params['map_tune'] > 0:
            print('prepared corrections: %d tracks, weight %g, grip * %g (%s)' % (
                len(MAPTUNE), C.params['map_tune'], C.params['map_tune_k'], MAPTUNE_FILE))
    logger= TelemetryLogger(C.logFile) if C.logFile else None
    if logger is not None:
        logger.params_note= params_src
    pert= perturb_from_env()    # spec 0038: None unless fitness.py --perturb
    if pert is not None:
        print('perturb: %s' % json.dumps(pert.p, sort_keys=True))
    resync= C.params['client_resync'] > 0.5
    resyncs= 0                  # answers not sent by client_resync
    echo= EchoSync() if C.params['echo_resync'] > 0.5 else None     # spec 0046
    try:
        for step in range(C.maxSteps,0,-1):
            C.get_servers_input()
            if C.so is None and not C.S.d:
                break           # spec 0045: race stopped before the first state packet, nothing to drive on
            t0= time.perf_counter()
            if pert is None:
                drive_example(C)
            else:
                S_true= C.S.d
                C.S.d= pert.sense(S_true)
                drive_example(C)
                C.S.d= S_true
            t_drive= (time.perf_counter() - t0)*1000.0
            skip= echo is not None and C.so is not None and echo.sensors(C.S.d.get('gear'))  # spec 0046
            sent= not skip
            if pert is not None:
                if not pert.respond(C, resync, skip):
                    resyncs+= 1
                    sent= False
            elif skip:
                pass            # spec 0046: an old answer is still in the server's queue
            elif resync and C.so is not None and server_waiting(C):
                resyncs+= 1     # spec 0038: the server already moved on, this answer would be late
                sent= False
            else:
                C.respond_to_server()
            if echo is not None and C.so is not None:
                echo.answer(C.S.d.get('gear'), C.R.d['gear'], sent)
            # After a server shutdown C.so is None and S.d is stale: skip it.
            if logger is not None and C.so is not None:
                ds= C.__dict__.get('_drive_state', {})
                logger.log(C.S.d, C.R.d, ds.get('diag'), tuple(ds.get('mapdb_diag', ('', '', '', ''))) + (t_drive,),
                           ds.get('opp_diag'), ds['contact']['diag'] if 'contact' in ds else '',
                           '' if sent else 2 if skip else 1, att_cols(ds))
    finally:
        # Runs on normal end, server shutdown and Ctrl+C alike.
        if logger is not None:
            logger.close()
        st= C.__dict__.get('_drive_state', {})
        if st.get('race') is not None:  # spec 0059
            print('other cars: %s, corrections: %s' % (st['race'] or 'none seen, driven alone',
                                                       'solo' if st.get('mapdb', {}).get('solo') else 'race'))
        if resync or pert is not None:
            print('client_resync: %d answers not sent (server already timed out)%s' % (
                resyncs, '' if pert is None else '; perturb stalls %d, holds %d, timeout events %d, final delay %d'
                % (pert.stalls, pert.holds, pert.lag_events, pert.lag)))
        if echo is not None:    # spec 0046
            print('echo_resync: %d lasting delays removed (%d answers not sent)%s' % (
                echo.count, echo.skipped, ', then no more: every shift was late' if echo.fails >= ECHO_FAILS else ''))
    C.shutdown()

if __name__ == "__main__":
    main()
