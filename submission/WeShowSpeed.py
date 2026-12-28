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
import io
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
MAPDB_FILE= 'inside this file: EMBEDDED_TRACK_MAPS'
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
MAPTUNE_FILE= 'inside this file: EMBEDDED_TRACK_TUNE'  # spec 0049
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
        with (open(path, encoding='utf-8') if path else io.StringIO(EMBEDDED_TRACK_MAPS)) as f:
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
        with (open(path, encoding='utf-8') if path else io.StringIO(EMBEDDED_TRACK_TUNE)) as fh:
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

# ================ TRACK DATA ================
# Geometry of the stock TORCS tracks and speed corrections for 19 of them (JSON, one line per track).
# Added by tools/build_single_file.py; the driver recognises the track from its sensors on lap 1.
EMBEDDED_TRACK_MAPS= r'''{"_license": "Derived from TORCS track files: GPL v2 or later; authors per track in \"copyright\" (from the track file header).", "_source": "Generated by tools/build_track_maps.py from the TORCS 1.3.7 track files (tracks/<category>/<name>/<name>.xml, Main Track segments) of the HPC image (hpc/torcs-env.def). len/width m, segs = [length m, curvature 1/m (> 0 = left)] from the start line along distFromStart; z = [s m, centre-line elevation m] points, linear between them.", "format": 1, "tracks": {
"dirt/dirt-1": {"copyright":"(C) 2001 by Eric Espi\ufffd","len":1072.932,"segs":[[157.997,0.0],[13.963,-0.025],[20.0,0.0],[13.963,0.025],[69.813,-0.0125],[41.888,-0.0166667],[34.982,0.0],[146.608,-0.0166667],[27.925,0.025],[80.0,0.0],[41.888,-0.0166667],[55.851,0.025],[80.0,0.0],[27.227,-0.0416667],[40.0,0.0],[54.978,-0.0333333],[70.0,0.0],[55.851,-0.0125],[40.0,0.0]],"turn":-6.28319,"width":10.0,"z":[[0.0,0.0],[5.0,0.0859],[10.0,0.3125],[15.0,0.6328],[25.0,1.3672],[30.0,1.6875],[35.0,1.9141],[40.0,2.0],[44.833,1.9606],[49.666,1.8519],[54.499,1.6875],[59.332,1.4815],[64.165,1.2477],[73.831,0.7523],[78.664,0.5185],[83.497,0.3125],[88.33,0.1481],[93.163,0.0394],[97.997,0.0],[101.747,0.0645],[105.497,0.2344],[109.247,0.4746],[116.747,1.0254],[120.497,1.2656],[124.247,1.4355],[127.997,1.5],[131.747,1.4742],[135.497,1.4062],[139.247,1.3102],[146.747,1.0898],[150.497,0.9938],[154.247,0.9258],[157.997,0.9],[160.789,0.929],[163.582,0.9983],[166.374,1.081],[169.167,1.1502],[171.959,1.1793],[175.959,1.2081],[179.959,1.2817],[183.959,1.3809],[187.959,1.4865],[191.959,1.5793],[205.922,1.8585],[212.903,2.0372],[219.884,2.283],[226.866,2.579],[233.847,2.9085],[247.81,3.601],[254.791,3.9306],[261.772,4.2266],[268.754,4.4723],[275.735,4.651],[280.971,4.7926],[286.207,4.9979],[291.443,5.2524],[296.679,5.5412],[301.915,5.8496],[307.151,6.1629],[312.387,6.4664],[317.623,6.7454],[499.213,15.8249],[504.798,16.0037],[510.383,16.026],[515.968,15.959],[521.553,15.8696],[527.138,15.8249],[532.138,15.9281],[537.138,16.1999],[542.138,16.5843],[552.138,17.4656],[557.138,17.8499],[562.138,18.1218],[572.138,18.3281],[577.138,18.5999],[582.138,18.9843],[592.138,19.8656],[597.138,20.2499],[602.138,20.5218],[607.138,20.6249],[615.516,20.4507],[623.893,20.0352],[632.271,19.5392],[640.649,19.1237],[649.026,18.9494],[656.007,18.884],[662.989,18.7051],[669.97,18.4389],[676.951,18.1117],[683.933,17.7495],[690.914,17.3786],[697.895,17.0252],[704.877,16.7154],[712.877,16.3498],[720.877,15.9026],[728.877,15.3882],[736.877,14.821],[744.877,14.2154],[752.877,13.5858],[760.877,12.9466],[768.877,12.3122],[776.877,11.697],[784.877,11.1154],[788.766,10.8844],[792.656,10.7233],[796.545,10.6129],[800.435,10.5343],[804.325,10.4685],[808.214,10.3962],[812.104,10.2986],[817.104,10.1251],[822.104,9.9111],[827.104,9.6658],[832.104,9.3986],[837.104,9.1189],[842.104,8.8361],[847.104,8.5595],[852.104,8.2986],[857.602,8.0446],[863.099,7.828],[868.597,7.6421],[874.095,7.4805],[879.593,7.3365],[885.091,7.2034],[890.588,7.0748],[896.086,6.9439],[901.584,6.8043],[907.082,6.6492],[912.082,6.2651],[917.082,5.4978],[922.082,4.4751],[932.082,2.1742],[937.082,1.1514],[942.082,0.3841],[947.082,0.0],[950.832,-0.1168],[954.582,-0.2406],[958.332,-0.3691],[965.832,-0.6309],[969.582,-0.7594],[973.332,-0.8832],[977.082,-1.0],[1032.932,-2.6755],[1037.932,-2.659],[1042.932,-2.37],[1047.932,-1.8993],[1057.932,-0.7762],[1062.932,-0.3055],[1067.932,-0.0165],[1072.932,0.0]]},
"dirt/dirt-2": {"copyright":"(C) 2000, 2012 by Eric Espie, Bernhard Wymann","len":1760.944,"segs":[[101.316,0.0232558],[210.0,0.0],[54.192,0.0434783],[111.745,0.0],[23.562,0.1],[57.215,0.0],[31.416,-0.05],[110.0,0.0],[31.416,-0.1],[90.0,0.0],[31.416,0.05],[40.0,0.0],[31.416,0.1],[30.0,0.0],[31.416,-0.1],[30.0,0.0],[23.562,-0.0333333],[62.832,-0.0125],[39.27,-0.02],[43.633,-0.01],[55.851,0.05],[150.0,0.0],[70.686,0.0333333],[300.0,0.0]],"turn":6.28318,"width":10.0,"z":[[0.0,0.0],[4.053,0.0047],[8.105,0.0182],[12.158,0.0397],[16.211,0.0686],[20.263,0.104],[24.316,0.1452],[28.369,0.1913],[32.421,0.2417],[36.474,0.2955],[40.527,0.352],[44.579,0.4104],[48.632,0.47],[52.684,0.53],[56.737,0.5896],[60.79,0.648],[64.842,0.7045],[68.895,0.7583],[72.948,0.8087],[77.0,0.8548],[81.053,0.896],[85.106,0.9314],[89.158,0.9603],[93.211,0.9818],[97.264,0.9953],[101.316,1.0],[141.317,1.0],[144.174,0.9825],[147.031,0.9417],[149.888,0.895],[152.746,0.8601],[155.603,0.8542],[158.46,0.895],[161.317,1.0],[164.174,1.3265],[167.031,1.9388],[169.888,2.7143],[172.746,3.5306],[175.603,4.2653],[178.46,4.7959],[181.317,5.0],[183.317,4.792],[185.317,4.296],[187.317,3.704],[189.317,3.208],[191.317,3.0],[193.317,3.104],[195.317,3.352],[197.317,3.648],[199.317,3.896],[201.317,4.0],[204.174,3.7784],[207.031,3.207],[209.888,2.4257],[212.746,1.5743],[215.603,0.793],[218.46,0.2216],[221.317,0.0],[231.317,0.0],[233.46,0.1108],[235.603,0.3965],[237.746,0.7872],[239.888,1.2128],[242.031,1.6035],[244.174,1.8892],[246.317,2.0],[248.46,1.8892],[250.603,1.6035],[252.746,1.2128],[254.888,0.7872],[257.031,0.3965],[259.174,0.1108],[261.317,0.0],[311.316,0.0],[314.327,0.0089],[317.338,0.0343],[320.348,0.0741],[323.359,0.1262],[326.37,0.1886],[329.38,0.2593],[332.391,0.3361],[335.402,0.417],[341.423,0.583],[344.434,0.6639],[347.445,0.7407],[350.455,0.8114],[353.466,0.8738],[356.477,0.9259],[359.487,0.9657],[362.498,0.9911],[365.509,1.0],[368.366,1.1662],[371.223,1.5948],[374.08,2.1808],[376.938,2.8192],[379.795,3.4052],[382.652,3.8338],[385.51,4.0],[388.586,3.9326],[391.663,3.7451],[394.74,3.4593],[397.817,3.097],[400.894,2.68],[403.971,2.2303],[407.048,1.7697],[410.125,1.32],[413.202,0.903],[416.279,0.5407],[419.356,0.2549],[422.433,0.0674],[425.51,0.0],[500.816,0.0],[503.275,-0.0554],[505.735,-0.1983],[508.194,-0.3936],[510.653,-0.6064],[513.112,-0.8017],[515.572,-0.9446],[518.031,-1.0],[520.888,-0.9446],[523.745,-0.8017],[526.602,-0.6064],[529.46,-0.3936],[532.317,-0.1983],[535.174,-0.0554],[538.031,0.0],[589.447,0.0],[592.304,0.0481],[595.161,0.1808],[598.018,0.3805],[600.875,0.6297],[603.733,0.9111],[606.59,1.207],[612.304,1.793],[615.161,2.0889],[618.018,2.3703],[620.875,2.6195],[623.733,2.8192],[626.59,2.9519],[629.447,3.0],[631.447,2.896],[633.447,2.648],[635.447,2.352],[637.447,2.104],[639.447,2.0],[642.447,2.084],[645.447,2.312],[648.447,2.648],[651.447,3.056],[657.447,3.944],[660.447,4.352],[663.447,4.688],[666.447,4.916],[669.447,5.0],[671.447,4.824],[673.447,4.392],[675.447,3.848],[677.447,3.336],[679.447,3.0],[682.304,2.6968],[685.161,2.3703],[688.018,2.0379],[690.875,1.7172],[693.733,1.4257],[696.59,1.1808],[699.447,1.0],[701.018,0.9219],[702.588,0.8448],[704.159,0.769],[705.73,0.6949],[707.301,0.6229],[708.872,0.5531],[710.442,0.486],[712.013,0.4218],[713.584,0.3609],[715.155,0.3037],[716.726,0.2503],[718.296,0.2012],[719.867,0.1567],[721.438,0.117],[723.009,0.0826],[724.58,0.0537],[726.15,0.0307],[727.721,0.0139],[729.292,0.0035],[730.863,0.0],[733.72,0.0554],[736.577,0.1983],[739.434,0.3936],[742.291,0.6064],[745.149,0.8017],[748.006,0.9446],[750.863,1.0],[751.863,0.896],[752.863,0.648],[753.863,0.352],[754.863,0.104],[755.863,0.0],[756.863,0.052],[757.863,0.176],[758.863,0.324],[759.863,0.448],[760.863,0.5],[761.863,0.448],[762.863,0.324],[763.863,0.176],[764.863,0.052],[765.863,0.0],[766.863,0.052],[767.863,0.176],[768.863,0.324],[769.863,0.448],[770.863,0.5],[771.863,0.448],[772.863,0.324],[773.863,0.176],[774.863,0.052],[775.863,0.0],[776.863,0.052],[777.863,0.176],[778.863,0.324],[779.863,0.448],[780.863,0.5],[781.863,0.448],[782.863,0.324],[783.863,0.176],[784.863,0.052],[785.863,0.0],[786.863,0.052],[787.863,0.176],[788.863,0.324],[789.863,0.448],[790.863,0.5],[791.863,0.448],[792.863,0.324],[793.863,0.176],[794.863,0.052],[795.863,0.0],[796.863,0.052],[797.863,0.176],[798.863,0.324],[799.863,0.448],[800.863,0.5],[801.863,0.448],[802.863,0.324],[803.863,0.176],[804.863,0.052],[805.863,0.0],[806.863,0.052],[807.863,0.176],[808.863,0.324],[809.863,0.448],[810.863,0.5],[812.863,0.448],[814.863,0.324],[816.863,0.176],[818.863,0.052],[820.863,0.0],[824.004,0.028],[827.146,0.104],[830.288,0.216],[833.429,0.352],[839.712,0.648],[842.854,0.784],[845.996,0.896],[849.137,0.972],[852.279,1.0],[855.612,0.9803],[858.945,0.9259],[862.279,0.8438],[865.612,0.7407],[868.945,0.6238],[875.612,0.3762],[878.945,0.2593],[882.279,0.1562],[885.612,0.0741],[888.945,0.0197],[892.279,0.0],[923.695,0.0],[927.445,0.0859],[931.195,0.3125],[934.945,0.6328],[942.445,1.3672],[946.195,1.6875],[949.945,1.9141],[953.695,2.0],[985.111,2.0],[988.861,1.957],[992.611,1.8438],[996.361,1.6836],[1003.861,1.3164],[1007.611,1.1562],[1011.361,1.043],[1015.111,1.0],[1240.258,1.0],[1244.964,0.99],[1249.67,0.9617],[1254.376,0.9176],[1259.082,0.86],[1263.787,0.7914],[1268.493,0.7142],[1273.199,0.631],[1277.905,0.5441],[1282.611,0.4559],[1287.317,0.369],[1292.023,0.2858],[1296.729,0.2086],[1301.435,0.14],[1306.14,0.0824],[1310.846,0.0383],[1315.552,0.01],[1320.258,0.0],[1390.258,0.0],[1393.085,0.0047],[1395.913,0.0182],[1398.74,0.0397],[1401.568,0.0686],[1404.395,0.104],[1407.223,0.1452],[1410.05,0.1913],[1412.878,0.2417],[1415.705,0.2955],[1418.532,0.352],[1421.36,0.4104],[1424.187,0.47],[1427.015,0.53],[1429.842,0.5896],[1432.67,0.648],[1435.497,0.7045],[1438.324,0.7583],[1441.152,0.8087],[1443.979,0.8548],[1446.807,0.896],[1449.634,0.9314],[1452.462,0.9603],[1455.289,0.9818],[1458.116,0.9953],[1460.944,1.0],[1760.944,0.0]]},
"dirt/dirt-3": {"copyright":"(C) 2005 by Charalampos Alexopoulos","len":2205.932,"segs":[[120.0,0.0],[3.44,0.00666667],[3.44,0.00687679],[3.44,0.00710059],[3.44,0.00733945],[3.44,0.00759494],[3.44,0.00786885],[3.44,0.00816327],[3.44,0.00848057],[3.44,0.00882353],[3.44,0.0091954],[3.44,0.0096],[3.44,0.0100418],[3.44,0.0105263],[3.44,0.0110599],[3.44,0.0116505],[3.44,0.0123077],[3.44,0.0130435],[3.44,0.0138728],[3.44,0.0148148],[3.44,0.015894],[3.44,0.0171429],[3.44,0.0186047],[3.44,0.020339],[3.44,0.0224299],[3.44,0.025],[3.868,0.0166667],[3.868,0.0169643],[3.868,0.0172727],[3.868,0.0175926],[3.868,0.0179245],[3.868,0.0182692],[3.868,0.0186275],[3.868,0.019],[3.868,0.0193878],[3.868,0.0197917],[3.868,0.0202128],[3.868,0.0206522],[3.868,0.0211111],[3.868,0.0215909],[3.868,0.022093],[3.868,0.022619],[3.868,0.0231707],[3.868,0.02375],[3.868,0.024359],[3.868,0.025],[3.23,0.00588235],[3.23,0.00614334],[3.23,0.00642857],[3.23,0.00674157],[3.23,0.00708661],[3.23,0.00746888],[3.23,0.00789474],[3.23,0.00837209],[3.23,0.00891089],[3.23,0.00952381],[3.23,0.0102273],[3.23,0.0110429],[3.23,0.012],[3.23,0.0131387],[3.23,0.0145161],[3.23,0.0162162],[3.23,0.0183673],[3.23,0.0211765],[3.23,0.025],[50.0,0.0],[48.956,-0.00909091],[160.0,0.0],[62.832,-0.0125],[30.0,0.0],[3.908,-0.00769231],[3.908,-0.00756579],[3.908,-0.00744337],[3.908,-0.00732484],[3.908,-0.00721003],[3.908,-0.00709877],[3.908,-0.00699088],[3.908,-0.00688623],[3.908,-0.00678466],[3.908,-0.00668605],[3.908,-0.00659026],[3.908,-0.00649718],[3.908,-0.00640669],[3.908,-0.00631868],[3.908,-0.00623306],[3.908,-0.00614973],[3.908,-0.0060686],[3.908,-0.00598958],[3.908,-0.0059126],[3.908,-0.00583756],[3.908,-0.00576441],[3.908,-0.00569307],[3.908,-0.00562347],[3.908,-0.00555556],[30.0,0.0],[31.416,0.00666667],[30.0,0.0],[3.637,0.0222222],[3.637,0.0230769],[3.637,0.024],[3.637,0.025],[3.637,0.026087],[3.637,0.0272727],[3.637,0.0285714],[3.637,0.03],[3.637,0.0315789],[3.637,0.0333333],[3.637,0.0352941],[3.637,0.0375],[3.637,0.04],[3.99,0.0344828],[3.99,0.0343137],[3.99,0.0341463],[3.99,0.0339806],[3.99,0.0338164],[3.99,0.0336538],[3.99,0.0334928],[3.99,0.0333333],[30.0,0.0],[36.652,0.00285714],[70.0,0.0],[3.51,0.0133333],[3.51,0.013986],[3.51,0.0147059],[3.51,0.0155039],[3.51,0.0163934],[3.51,0.0173913],[3.51,0.0185185],[3.51,0.019802],[3.51,0.0212766],[3.51,0.0229885],[3.51,0.025],[50.0,0.0],[3.768,-0.00181818],[3.768,-0.00185784],[3.768,-0.00189926],[3.768,-0.00194257],[3.768,-0.0019879],[3.768,-0.0020354],[3.768,-0.00208522],[3.768,-0.00213755],[3.768,-0.00219256],[3.768,-0.00225049],[3.768,-0.00231156],[3.768,-0.00237603],[3.768,-0.00244421],[3.768,-0.00251641],[3.768,-0.00259301],[3.768,-0.00267442],[3.768,-0.0027611],[3.768,-0.0028536],[3.768,-0.0029525],[3.768,-0.00305851],[3.768,-0.00317241],[3.768,-0.00329513],[3.768,-0.00342772],[3.768,-0.00357143],[3.095,-0.00714286],[3.095,-0.00760234],[3.095,-0.008125],[3.095,-0.00872483],[3.095,-0.00942029],[3.095,-0.0102362],[3.095,-0.0112069],[3.095,-0.012381],[3.095,-0.0138298],[3.095,-0.0156627],[3.095,-0.0180556],[3.095,-0.0213115],[3.095,-0.026],[3.095,-0.0333333],[100.0,0.0],[3.828,-0.01],[3.828,-0.00987654],[3.828,-0.0097561],[3.828,-0.00963855],[3.828,-0.00952381],[3.828,-0.00941176],[3.828,-0.00930233],[3.828,-0.0091954],[3.828,-0.00909091],[3.828,-0.00898876],[3.828,-0.00888889],[3.828,-0.00879121],[3.828,-0.00869565],[3.828,-0.00860215],[3.828,-0.00851064],[3.828,-0.00842105],[3.828,-0.00833333],[60.0,0.0],[3.818,0.0142857],[3.818,0.0145833],[3.818,0.0148936],[3.818,0.0152174],[3.818,0.0155556],[3.818,0.0159091],[3.818,0.0162791],[3.818,0.0166667],[3.818,0.0170732],[3.818,0.0175],[3.818,0.0179487],[3.818,0.0184211],[3.818,0.0189189],[3.818,0.0194444],[3.818,0.02],[3.818,0.0205882],[3.818,0.0212121],[3.818,0.021875],[3.818,0.0225806],[3.818,0.0233333],[3.818,0.0241379],[3.818,0.025],[3.875,0.015528],[3.875,0.0156681],[3.875,0.0158108],[3.875,0.0159561],[3.875,0.0161041],[3.875,0.0162549],[3.875,0.0164085],[3.875,0.0165651],[3.875,0.0167246],[3.875,0.0168873],[3.875,0.0170532],[3.875,0.0172224],[3.875,0.0173949],[3.875,0.017571],[3.875,0.0177506],[3.875,0.017934],[3.875,0.0181212],[3.875,0.0183123],[3.875,0.0185076],[3.875,0.018707],[3.875,0.0189107],[3.875,0.019119],[3.875,0.0193319],[3.875,0.0195496],[3.875,0.0197722],[3.875,0.02],[215.42,0.0],[45.379,-0.005],[50.0,0.0],[45.379,-0.00769231],[120.0,0.0]],"turn":6.28319,"width":10.0,"z":[[0.0,6.0],[9.231,6.0674],[18.462,6.2549],[27.692,6.5407],[36.923,6.903],[46.154,7.32],[55.385,7.7697],[64.615,8.2303],[73.846,8.68],[83.077,9.097],[92.308,9.4593],[101.538,9.7451],[110.769,9.9326],[120.0,10.0],[123.44,10.0017],[126.88,10.0071],[130.319,10.0165],[133.759,10.0303],[137.199,10.0488],[140.639,10.0726],[144.078,10.1018],[147.518,10.137],[150.958,10.1784],[154.398,10.2265],[157.838,10.2816],[161.277,10.3441],[164.717,10.4144],[168.157,10.4928],[171.597,10.5797],[175.036,10.6756],[178.476,10.7807],[181.916,10.8954],[185.356,11.0202],[188.795,11.1553],[192.235,11.3012],[195.675,11.4583],[199.115,11.6268],[202.555,11.8073],[205.994,12.0],[209.863,12.1896],[213.731,12.3667],[217.6,12.5327],[221.468,12.689],[225.336,12.8369],[229.205,12.9779],[233.073,13.1133],[236.942,13.2445],[240.81,13.3729],[248.547,13.6271],[252.415,13.7555],[256.284,13.8867],[260.152,14.0221],[264.021,14.1631],[267.889,14.311],[271.758,14.4673],[275.626,14.6333],[279.494,14.8104],[283.363,15.0],[286.593,15.2036],[289.823,15.4271],[293.053,15.668],[296.283,15.9242],[299.513,16.1932],[302.743,16.4727],[305.973,16.7604],[309.203,17.0539],[312.433,17.3509],[315.663,17.6491],[318.893,17.9461],[322.123,18.2396],[325.353,18.5273],[328.583,18.8068],[331.813,19.0758],[335.043,19.332],[338.273,19.5729],[341.503,19.7964],[344.733,20.0],[361.4,20.963],[378.067,22.037],[394.733,23.0],[398.499,23.1639],[402.265,23.2843],[406.031,23.3692],[409.797,23.4263],[413.563,23.4637],[417.329,23.4892],[421.095,23.5108],[424.86,23.5363],[428.626,23.5737],[432.392,23.6308],[436.158,23.7157],[439.924,23.8361],[443.69,24.0],[453.023,24.1528],[462.357,23.7346],[471.69,22.8304],[481.023,21.5251],[490.357,19.9037],[499.69,18.0512],[509.023,16.0526],[518.357,13.9928],[527.69,11.9568],[537.023,10.0296],[546.357,8.2962],[555.69,6.8416],[565.023,5.7507],[574.357,5.1085],[583.69,5.0],[587.023,5.1713],[590.357,5.5037],[593.69,5.925],[597.023,6.363],[600.357,6.7454],[603.69,7.0],[607.617,7.2621],[611.544,7.6444],[615.471,8.1297],[619.398,8.7008],[623.325,9.3405],[627.252,10.0317],[631.179,10.7573],[639.033,12.2427],[642.96,12.9683],[646.887,13.6595],[650.814,14.2992],[654.741,14.8703],[658.668,15.3556],[662.595,15.7379],[666.522,16.0],[674.022,16.4531],[689.022,17.5469],[696.522,18.0],[700.429,18.1567],[704.337,18.236],[708.245,18.2429],[712.153,18.1828],[716.06,18.061],[719.968,17.8827],[723.876,17.6531],[727.783,17.3775],[731.691,17.0612],[735.599,16.7094],[739.506,16.3273],[743.414,15.9203],[747.322,15.4935],[751.23,15.0523],[755.137,14.6018],[759.045,14.1474],[762.953,13.6943],[766.86,13.2477],[770.768,12.8129],[774.676,12.3952],[778.584,11.9998],[782.491,11.632],[786.399,11.297],[790.307,11.0],[795.307,10.6204],[800.307,10.1963],[810.307,9.3037],[815.307,8.8796],[820.307,8.5],[824.234,8.1821],[828.161,7.8001],[832.088,7.3868],[836.015,6.9751],[839.942,6.5977],[843.869,6.2875],[847.796,6.0774],[851.723,6.0],[861.723,6.237],[871.723,6.6963],[881.723,7.0],[885.359,7.0355],[888.996,7.0686],[892.633,7.1018],[896.269,7.1377],[899.906,7.1787],[903.543,7.2275],[907.179,7.2867],[910.816,7.3586],[914.453,7.4459],[918.09,7.5512],[921.726,7.6769],[925.363,7.8257],[929.0,8.0],[932.989,8.2169],[936.979,8.4621],[940.969,8.7263],[948.949,9.2737],[952.938,9.5379],[956.928,9.7831],[960.918,10.0],[990.918,12.0],[994.583,12.2159],[998.248,12.4879],[1001.913,12.8019],[1005.579,13.144],[1012.909,13.856],[1016.574,14.1981],[1020.239,14.5121],[1023.905,14.7841],[1027.57,15.0],[1050.903,16.037],[1074.236,16.963],[1097.57,18.0],[1101.08,18.1426],[1104.59,18.2114],[1108.1,18.2155],[1111.61,18.1639],[1115.12,18.0656],[1118.63,17.9296],[1122.14,17.765],[1125.65,17.5807],[1129.16,17.3857],[1132.669,17.1892],[1136.179,17.0],[1144.513,16.456],[1152.846,15.7037],[1161.179,14.8125],[1177.846,12.8912],[1186.179,12.0],[1189.947,11.972],[1193.716,11.8905],[1197.484,11.7592],[1201.252,11.5818],[1205.02,11.3618],[1208.788,11.1031],[1212.556,10.8092],[1216.324,10.4839],[1220.092,10.1308],[1223.86,9.7536],[1227.628,9.356],[1231.396,8.9416],[1235.164,8.5141],[1238.932,8.0773],[1242.7,7.6347],[1246.468,7.1901],[1250.236,6.747],[1254.004,6.3093],[1257.772,5.8806],[1261.54,5.4644],[1265.308,5.0647],[1269.076,4.6849],[1272.844,4.3288],[1276.613,4.0],[1279.707,3.6951],[1282.802,3.3941],[1285.897,3.1023],[1288.991,2.825],[1292.086,2.5673],[1295.181,2.3346],[1298.275,2.1321],[1301.37,1.965],[1304.465,1.8386],[1307.559,1.7581],[1310.654,1.7287],[1313.749,1.7558],[1316.843,1.8444],[1319.938,2.0],[1326.302,2.3065],[1332.665,2.5928],[1339.029,2.8633],[1345.392,3.1225],[1351.756,3.3749],[1358.12,3.6251],[1364.483,3.8775],[1370.847,4.1367],[1377.211,4.4072],[1383.574,4.6935],[1389.938,5.0],[1393.688,5.207],[1401.188,5.668],[1404.938,5.875],[1408.688,6.0352],[1412.438,6.125],[1416.188,6.1211],[1419.938,6.0],[1423.766,5.8206],[1427.594,5.6644],[1431.421,5.5282],[1435.249,5.409],[1439.077,5.3037],[1442.905,5.2092],[1446.733,5.1225],[1450.56,5.0403],[1454.388,4.9597],[1458.216,4.8775],[1462.044,4.7908],[1465.871,4.6963],[1469.699,4.591],[1473.527,4.4718],[1477.355,4.3356],[1481.183,4.1794],[1485.01,4.0],[1497.01,3.608],[1509.01,3.504],[1521.01,3.496],[1533.01,3.392],[1545.01,3.0],[1548.828,2.8036],[1552.646,2.6081],[1556.464,2.4152],[1560.282,2.2267],[1564.1,2.0442],[1567.918,1.8693],[1571.736,1.7039],[1575.554,1.5496],[1579.372,1.4081],[1583.19,1.281],[1587.008,1.1701],[1590.826,1.077],[1594.644,1.0035],[1598.462,0.9512],[1602.28,0.9218],[1606.098,0.9171],[1609.916,0.9386],[1613.734,0.9881],[1617.552,1.0673],[1621.369,1.1779],[1625.187,1.3216],[1629.005,1.5],[1632.88,1.6852],[1636.755,1.8513],[1640.63,1.9987],[1644.505,2.1277],[1648.38,2.2386],[1652.255,2.3318],[1656.13,2.4076],[1660.005,2.4664],[1663.88,2.5085],[1667.755,2.5342],[1671.63,2.5439],[1675.505,2.5379],[1679.38,2.5166],[1683.255,2.4803],[1687.13,2.4294],[1691.005,2.3642],[1694.88,2.285],[1698.755,2.1921],[1702.63,2.086],[1706.505,1.967],[1710.38,1.8353],[1714.255,1.6914],[1718.13,1.5356],[1722.005,1.3682],[1725.88,1.1895],[1729.755,1.0],[1733.652,0.7826],[1737.549,0.5234],[1741.445,0.2273],[1745.342,-0.1006],[1749.239,-0.4554],[1753.136,-0.832],[1757.033,-1.2254],[1760.929,-1.6307],[1764.826,-2.043],[1768.723,-2.457],[1772.62,-2.868],[1776.517,-3.2709],[1780.413,-3.6607],[1784.31,-4.0324],[1788.207,-4.381],[1792.104,-4.7016],[1796.001,-4.9891],[1799.897,-5.2386],[1803.794,-5.445],[1807.691,-5.6034],[1811.588,-5.7087],[1815.485,-5.756],[1819.381,-5.7404],[1823.278,-5.6567],[1827.175,-5.5],[1833.175,-5.0],[1853.175,-5.0],[1856.875,-5.0306],[1860.575,-5.1112],[1864.275,-5.2246],[1867.975,-5.3536],[1871.675,-5.4813],[1875.375,-5.5904],[1879.075,-5.6639],[1882.775,-5.6848],[1886.475,-5.6359],[1890.175,-5.5],[1894.104,-5.227],[1898.032,-4.8163],[1901.961,-4.2908],[1905.889,-3.6735],[1909.818,-2.9872],[1913.746,-2.2551],[1921.604,-0.7449],[1925.532,-0.0128],[1929.461,0.6735],[1933.389,1.2908],[1937.318,1.8163],[1941.246,2.227],[1945.175,2.5],[1948.957,2.6832],[1952.738,2.8522],[1956.52,3.0035],[1960.301,3.1338],[1964.083,3.2396],[1967.864,3.3172],[1971.646,3.3634],[1975.427,3.3746],[1979.209,3.3473],[1982.991,3.2781],[1986.772,3.1635],[1990.554,3.0],[1994.4,2.9832],[1998.246,2.9363],[2002.092,2.8648],[2005.938,2.7742],[2009.784,2.67],[2013.631,2.5576],[2017.477,2.4424],[2021.323,2.33],[2025.169,2.2258],[2029.015,2.1352],[2032.861,2.0637],[2036.707,2.0168],[2040.554,2.0],[2085.932,2.0],[2095.163,2.0674],[2104.394,2.2549],[2113.624,2.5407],[2122.855,2.903],[2132.086,3.32],[2141.317,3.7697],[2150.548,4.2303],[2159.778,4.68],[2169.009,5.097],[2178.24,5.4593],[2187.471,5.7451],[2196.701,5.9326],[2205.932,6.0]]},
"dirt/dirt-4": {"copyright":"(C) 1999 by Eric Espie","len":3260.426,"segs":[[205.0,0.0],[29.671,-0.01],[50.0,0.0],[62.832,0.01],[132.645,-0.0025],[161.268,0.0142857],[43.982,-0.0166667],[39.095,0.0142857],[36.652,-0.0166667],[33.51,0.0166667],[157.08,0.00833333],[191.986,-0.01],[209.44,0.00666667],[41.888,-0.0125],[235.619,0.00666667],[50.0,0.0],[78.54,0.02],[55.851,-0.025],[8.727,0.02],[76.794,-0.025],[34.907,0.01],[66.323,0.025],[25.133,-0.0125],[36.652,0.0142857],[90.757,-0.025],[11.17,0.025],[125.664,0.0111111],[46.077,0.025],[56.549,-0.0166667],[57.596,0.02],[39.794,-0.025],[90.0,0.0],[78.54,0.02],[32.812,-0.025],[192.999,0.0103093],[97.01,-0.00809608],[277.866,0.0]],"turn":6.28319,"width":16.0,"z":[[0.0,0.0],[234.671,0.0],[240.226,-0.0233],[245.782,-0.0878],[251.337,-0.1852],[256.893,-0.3073],[262.448,-0.4458],[273.559,-0.7394],[279.115,-0.8779],[284.671,-1.0],[480.147,-4.9095],[486.12,-5.0203],[492.093,-5.1144],[498.066,-5.1927],[504.039,-5.2563],[510.012,-5.3061],[515.985,-5.3431],[521.958,-5.3684],[527.931,-5.3828],[533.904,-5.3874],[539.877,-5.3831],[545.849,-5.371],[551.822,-5.352],[557.795,-5.3271],[563.768,-5.2972],[569.741,-5.2635],[575.714,-5.2268],[581.687,-5.1881],[593.633,-5.1088],[599.606,-5.0701],[605.578,-5.0334],[611.551,-4.9997],[617.524,-4.9698],[623.497,-4.9449],[629.47,-4.9259],[635.443,-4.9138],[641.416,-4.9095],[646.914,-4.8709],[652.411,-4.7652],[657.909,-4.608],[663.407,-4.4147],[668.905,-4.2008],[674.403,-3.9818],[679.9,-3.773],[685.398,-3.5901],[794.656,-0.3123],[800.474,-0.1336],[806.291,0.0533],[812.109,0.2479],[817.927,0.4496],[823.745,0.6581],[829.562,0.8728],[835.38,1.0932],[841.198,1.3189],[847.016,1.5493],[852.833,1.7841],[858.651,2.0227],[864.469,2.2647],[870.287,2.5096],[876.105,2.7568],[881.922,3.0059],[887.74,3.2565],[893.558,3.5081],[905.193,4.0121],[911.011,4.2637],[916.829,4.5142],[922.647,4.7634],[928.464,5.0106],[934.282,5.2555],[940.1,5.4974],[945.918,5.7361],[951.735,5.9708],[957.735,6.2034],[963.735,6.4218],[969.734,6.6265],[975.734,6.8183],[981.733,6.9979],[987.733,7.1661],[993.732,7.3234],[999.732,7.4707],[1005.732,7.6087],[1011.731,7.7379],[1017.731,7.8592],[1023.73,7.9732],[1029.73,8.0807],[1035.729,8.1822],[1041.729,8.2787],[1047.729,8.3707],[1053.728,8.4589],[1059.728,8.5441],[1065.727,8.6269],[1071.727,8.7081],[1077.726,8.7884],[1083.726,8.8684],[1089.726,8.949],[1095.725,9.0306],[1101.725,9.1142],[1107.724,9.2003],[1113.724,9.2897],[1119.723,9.3831],[1125.723,9.4812],[1131.723,9.5846],[1137.722,9.6942],[1143.722,9.8106],[1149.706,9.9235],[1155.69,10.0234],[1161.674,10.1107],[1167.658,10.1861],[1173.642,10.2502],[1179.626,10.3036],[1185.61,10.3467],[1191.594,10.3803],[1197.578,10.405],[1203.562,10.4212],[1209.546,10.4296],[1215.529,10.4308],[1221.513,10.4253],[1227.497,10.4138],[1233.481,10.3968],[1239.465,10.3749],[1245.449,10.3487],[1251.433,10.3188],[1257.417,10.2858],[1263.401,10.2502],[1269.385,10.2127],[1275.369,10.1738],[1281.353,10.1341],[1287.337,10.0943],[1293.321,10.0548],[1299.305,10.0163],[1305.289,9.9794],[1311.273,9.9446],[1317.257,9.9126],[1323.241,9.8838],[1329.225,9.859],[1335.209,9.8387],[1341.193,9.8235],[1347.177,9.8139],[1353.161,9.8106],[1395.049,9.8106],[1400.94,9.8018],[1406.83,9.7761],[1412.721,9.734],[1418.611,9.6763],[1424.501,9.6035],[1430.392,9.5163],[1436.282,9.4155],[1442.173,9.3016],[1448.063,9.1754],[1453.954,9.0374],[1459.844,8.8885],[1465.735,8.7291],[1471.625,8.56],[1477.516,8.3818],[1483.406,8.1953],[1489.297,8.001],[1495.187,7.7997],[1501.078,7.5919],[1506.968,7.3784],[1512.859,7.1599],[1518.749,6.9369],[1524.64,6.7101],[1530.53,6.4803],[1536.421,6.248],[1542.311,6.014],[1548.202,5.7788],[1554.092,5.5432],[1559.983,5.3079],[1565.873,5.0734],[1571.764,4.8405],[1577.654,4.6097],[1583.545,4.3819],[1589.435,4.1576],[1595.326,3.9375],[1601.216,3.7222],[1607.107,3.5125],[1612.997,3.3089],[1618.888,3.1122],[1624.778,2.923],[1630.669,2.742],[1636.224,2.5637],[1641.78,2.3648],[1647.335,2.1494],[1652.891,1.9217],[1658.446,1.6857],[1669.557,1.2056],[1675.113,0.9697],[1680.669,0.742],[1686.279,0.5485],[1691.888,0.4123],[1697.498,0.3264],[1703.108,0.284],[1708.718,0.2783],[1714.328,0.3023],[1719.938,0.3493],[1725.548,0.4123],[1731.158,0.4844],[1736.768,0.5588],[1742.378,0.6286],[1747.988,0.687],[1753.598,0.7271],[1759.208,0.742],[1764.793,0.7632],[1770.378,0.8224],[1775.963,0.9129],[1781.549,1.0279],[1787.134,1.1609],[1792.719,1.305],[1798.304,1.4535],[1803.889,1.5999],[1809.474,1.7372],[1815.059,1.859],[1819.422,1.979],[1823.786,2.1208],[1829.693,2.3068],[1835.6,2.5088],[1841.507,2.7248],[1847.415,2.9527],[1853.322,3.1904],[1859.229,3.4358],[1865.136,3.6867],[1871.044,3.9412],[1876.951,4.1971],[1882.858,4.4522],[1888.765,4.7046],[1894.673,4.9521],[1900.58,5.1926],[1906.398,5.4511],[1912.216,5.7485],[1923.851,6.382],[1929.669,6.6793],[1935.487,6.9379],[1941.013,7.1502],[1946.54,7.3463],[1952.067,7.5286],[1957.594,7.6994],[1963.121,7.861],[1968.648,8.0156],[1974.175,8.1657],[1985.228,8.4612],[1990.755,8.6113],[1996.282,8.766],[2001.809,8.9276],[2006.836,9.0241],[2011.862,9.0362],[2016.889,9.0],[2021.915,8.9517],[2026.942,8.9276],[2032.178,8.8998],[2037.414,8.825],[2042.65,8.716],[2047.886,8.5856],[2053.122,8.4467],[2058.358,8.3121],[2063.594,8.1945],[2069.266,8.0742],[2074.938,7.9411],[2080.611,7.7964],[2086.283,7.6415],[2091.955,7.4777],[2097.628,7.3065],[2103.3,7.129],[2108.972,6.9466],[2114.645,6.7607],[2120.317,6.5726],[2125.989,6.3836],[2131.662,6.195],[2137.334,6.0083],[2143.006,5.8246],[2148.679,5.6453],[2154.351,5.4718],[2159.936,5.2205],[2165.521,4.9133],[2393.81,-6.5011],[2399.57,-6.7563],[2405.329,-6.9527],[2411.089,-7.1007],[2416.848,-7.2107],[2422.608,-7.2931],[2428.368,-7.3582],[2434.127,-7.4163],[2439.887,-7.478],[2445.646,-7.5534],[2451.406,-7.653],[2457.091,-7.7366],[2462.775,-7.7691],[2468.46,-7.7644],[2474.145,-7.7366],[2479.83,-7.6995],[2485.515,-7.667],[2491.199,-7.653],[2496.824,-7.6326],[2502.449,-7.5739],[2508.074,-7.481],[2513.699,-7.3577],[2519.324,-7.2081],[2524.949,-7.0361],[2530.574,-6.8456],[2536.199,-6.6405],[2541.824,-6.425],[2547.449,-6.2029],[2553.074,-5.9781],[2558.699,-5.7546],[2564.324,-5.5364],[2569.949,-5.3275],[2575.574,-5.1317],[2581.199,-4.953],[2659.739,-2.5969],[2665.208,-2.4829],[2670.677,-2.451],[2676.145,-2.4738],[2687.083,-2.5741],[2692.551,-2.5969],[2698.4,-2.5898],[2704.248,-2.5694],[2710.097,-2.5364],[2715.945,-2.4916],[2721.794,-2.4361],[2727.642,-2.3705],[2733.491,-2.2959],[2739.339,-2.213],[2745.187,-2.1227],[2751.036,-2.026],[2756.884,-1.9236],[2762.733,-1.8164],[2768.581,-1.7054],[2774.43,-1.5913],[2780.278,-1.475],[2786.126,-1.3574],[2791.975,-1.2394],[2797.823,-1.1219],[2803.672,-1.0056],[2809.52,-0.8915],[2815.369,-0.7804],[2821.217,-0.6733],[2827.066,-0.5709],[2832.914,-0.4741],[2838.762,-0.3839],[2844.611,-0.301],[2850.459,-0.2263],[2856.308,-0.1608],[2862.156,-0.1052],[2868.005,-0.0605],[2873.853,-0.0275],[2879.701,-0.007],[2885.55,0.0],[3260.426,0.0]]},
"dirt/dirt-5": {"copyright":"(C) 2001 by Eric Espi\ufffd","len":1072.932,"segs":[[80.0,0.0],[55.851,-0.0125],[70.0,0.0],[54.978,-0.0333333],[40.0,0.0],[27.227,-0.0416667],[80.0,0.0],[55.851,0.025],[41.888,-0.0166667],[80.0,0.0],[27.925,0.025],[146.608,-0.0166667],[34.982,0.0],[41.888,-0.0166667],[69.813,-0.0125],[13.963,0.025],[20.0,0.0],[13.963,-0.025],[117.997,0.0]],"turn":-6.28319,"width":10.0,"z":[[0.0,0.0],[5.0,0.0859],[10.0,0.3125],[15.0,0.6328],[25.0,1.3672],[30.0,1.6875],[35.0,1.9141],[40.0,2.0],[45.0,1.9141],[50.0,1.6875],[55.0,1.3672],[65.0,0.6328],[70.0,0.3125],[75.0,0.0859],[80.0,0.0],[135.851,0.0],[139.601,-0.043],[143.351,-0.1562],[147.101,-0.3164],[154.601,-0.6836],[158.351,-0.8438],[162.101,-0.957],[165.851,-1.0],[170.851,-0.957],[175.851,-0.8438],[180.851,-0.6836],[190.851,-0.3164],[195.851,-0.1563],[200.851,-0.043],[205.851,0.0],[211.348,0.0313],[216.846,0.1188],[222.344,0.2523],[227.842,0.4222],[233.339,0.6185],[238.837,0.8313],[244.335,1.0506],[249.833,1.2667],[255.331,1.4696],[260.828,1.6493],[265.828,1.8228],[270.828,2.0368],[275.828,2.2821],[280.828,2.5493],[285.828,2.829],[290.828,3.1118],[295.828,3.3884],[300.828,3.6493],[304.718,3.8232],[308.608,3.9621],[312.497,4.0756],[316.387,4.1732],[320.276,4.2645],[324.166,4.359],[328.056,4.4662],[336.056,4.767],[344.056,5.1766],[352.056,5.6758],[360.056,6.2454],[368.056,6.8662],[376.056,7.519],[384.056,8.1846],[392.056,8.8438],[400.056,9.4774],[408.056,10.0662],[415.037,10.5058],[422.018,10.8603],[428.999,11.1493],[435.981,11.3926],[442.962,11.6097],[449.943,11.8202],[456.925,12.0438],[463.906,12.3002],[472.284,12.6889],[480.661,13.1312],[489.039,13.5468],[497.416,13.8551],[505.794,13.9757],[510.794,14.0788],[515.794,14.3507],[520.794,14.7351],[530.794,15.6163],[535.794,16.0007],[540.794,16.2726],[545.794,16.3757],[550.794,16.2726],[555.794,16.0007],[560.794,15.6163],[570.794,14.7351],[575.794,14.3507],[580.794,14.0788],[585.794,13.9757],[613.719,13.9757],[623.493,13.9127],[633.267,13.7324],[643.041,13.4479],[652.815,13.0722],[662.588,12.6182],[672.362,12.0991],[682.136,11.5279],[691.91,10.9176],[701.684,10.2812],[721.232,8.9823],[731.005,8.346],[740.779,7.7356],[750.553,7.1644],[760.327,6.6453],[837.197,2.8018],[844.179,2.4534],[851.16,2.1092],[858.141,1.7734],[865.123,1.4502],[872.104,1.1437],[879.085,0.8582],[886.066,0.5978],[893.048,0.3667],[900.029,0.1691],[907.01,0.0093],[940.973,-0.67],[943.766,-0.7348],[946.558,-0.8085],[949.351,-0.8778],[952.143,-0.9291],[954.936,-0.9492],[958.686,-0.8848],[962.436,-0.7149],[966.186,-0.4746],[973.686,0.0761],[977.436,0.3164],[981.186,0.4863],[984.936,0.5508],[988.686,0.4863],[992.436,0.3164],[996.186,0.0761],[1003.686,-0.4746],[1007.436,-0.7149],[1011.186,-0.8848],[1014.936,-0.9492],[1019.769,-0.9306],[1024.602,-0.8789],[1029.435,-0.8009],[1034.268,-0.7031],[1039.101,-0.5922],[1048.767,-0.3571],[1053.6,-0.2461],[1058.433,-0.1483],[1063.266,-0.0703],[1068.099,-0.0187],[1072.932,0.0]]},
"dirt/dirt-6": {"copyright":"(C) 2000 by Eric Espie","len":3147.463,"segs":[[250.0,0.0],[70.686,0.0333333],[100.0,0.0],[78.54,0.01],[50.0,0.0],[70.686,-0.0333333],[50.0,0.0],[61.087,-0.02],[50.0,0.0],[43.633,0.02],[50.0,0.0],[21.817,-0.02],[50.0,0.0],[47.124,-0.0333333],[120.0,0.0],[57.596,0.0333333],[261.799,0.00333333],[52.36,-0.0333333],[36.652,0.0142857],[47.124,0.0333333],[125.664,0.0125],[150.0,0.0],[47.124,0.0333333],[31.416,-0.05],[450.0,0.0],[39.27,0.02],[30.0,0.0],[47.124,0.0333333],[80.0,0.0],[70.686,-0.0333333],[150.0,0.0],[47.124,0.0333333],[73.813,0.0],[47.124,0.0333333],[189.016,0.0]],"turn":6.28319,"width":15.0,"z":[[0.0,0.0],[50.0,0.0],[56.897,0.0187],[63.793,0.0735],[70.69,0.1624],[77.586,0.2834],[84.483,0.4346],[91.379,0.614],[98.276,0.8197],[105.172,1.0497],[112.069,1.3019],[118.966,1.5745],[125.862,1.8654],[132.759,2.1728],[139.655,2.4946],[146.552,2.8288],[153.448,3.1736],[160.345,3.5268],[167.241,3.8867],[174.138,4.2511],[181.034,4.6181],[187.931,4.9859],[194.828,5.3522],[201.724,5.7154],[208.621,6.0732],[215.517,6.4239],[222.414,6.7653],[229.31,7.0957],[236.207,7.4129],[243.103,7.715],[250.0,8.0],[619.911,22.7965],[626.161,23.0308],[632.411,23.234],[638.661,23.4058],[644.911,23.5465],[651.161,23.6558],[657.411,23.734],[663.661,23.7808],[669.911,23.7965],[730.998,23.7965],[737.248,23.7672],[743.498,23.6871],[749.748,23.5679],[755.998,23.4215],[762.248,23.2594],[768.498,23.0933],[774.748,22.9351],[780.998,22.7965],[1694.766,4.5211],[1701.585,4.3968],[1708.403,4.2957],[1715.221,4.216],[1722.039,4.156],[1728.857,4.114],[1735.675,4.0883],[1742.494,4.0773],[1749.312,4.0793],[1756.13,4.0926],[1762.948,4.1154],[1769.766,4.1461],[1776.585,4.183],[1783.403,4.2244],[1790.221,4.2687],[1797.039,4.314],[1803.857,4.3588],[1810.675,4.4014],[1817.494,4.4399],[1824.312,4.4729],[1831.13,4.4986],[1837.948,4.5152],[1844.766,4.5211],[2023.306,4.5211],[2029.556,4.6706],[2035.806,5.0647],[2042.056,5.6218],[2054.556,6.8993],[2060.806,7.4564],[2067.056,7.8505],[2073.306,8.0],[2079.556,7.8711],[2085.806,7.5312],[2092.056,7.0508],[2104.556,5.9492],[2110.806,5.4688],[2117.056,5.1289],[2123.306,5.0],[2129.556,4.9141],[2135.806,4.6875],[2142.056,4.3672],[2154.556,3.6328],[2160.806,3.3125],[2167.056,3.0859],[2173.306,3.0],[2179.556,3.0859],[2185.806,3.3125],[2192.056,3.6328],[2204.556,4.3672],[2210.806,4.6875],[2217.056,4.9141],[2223.306,5.0],[2958.447,5.0],[2965.197,4.9813],[2971.948,4.9271],[2978.699,4.8401],[2985.449,4.723],[2992.2,4.5786],[2998.95,4.4096],[3005.701,4.2188],[3012.452,4.0087],[3019.202,3.7823],[3025.953,3.5423],[3032.703,3.2913],[3039.454,3.0321],[3046.204,2.7674],[3059.706,2.2326],[3066.456,1.9679],[3073.207,1.7087],[3079.957,1.4577],[3086.708,1.2177],[3093.459,0.9913],[3100.209,0.7812],[3106.96,0.5904],[3113.71,0.4214],[3120.461,0.277],[3127.211,0.1599],[3133.962,0.0729],[3140.713,0.0187],[3147.463,0.0]]},
"dirt/mixed-1": {"copyright":"(C) 2000 by Eric Espie","len":1014.218,"segs":[[101.924,0.0],[31.416,-0.05],[7.854,-0.1],[20.0,0.0],[31.416,0.05],[20.0,0.0],[15.708,-0.1],[90.0,0.0],[15.708,-0.1],[10.0,0.0],[15.708,-0.1],[10.0,0.0],[23.562,0.0666667],[15.708,-0.1],[40.0,0.0],[31.416,0.1],[30.0,0.0],[15.708,-0.05],[50.0,0.0],[31.416,0.1],[30.0,0.0],[15.708,-0.1],[30.0,0.0],[15.708,-0.1],[70.0,0.0],[31.416,-0.05],[112.427,0.0],[31.416,-0.05],[70.0,0.0]],"turn":-6.28319,"width":10.0,"z":[[0.0,0.0],[1014.218,0.0]]},
"dirt/mixed-2": {"copyright":"(C) 2000 by Eric Espie","len":1412.897,"segs":[[30.0,0.0],[7.854,-0.1],[30.0,0.0],[7.854,0.1],[30.0,0.0],[7.854,0.1],[30.0,0.0],[15.708,0.1],[94.248,-0.05],[7.854,0.1],[90.0,0.0],[47.124,-0.0333333],[60.0,0.0],[47.124,-0.0666667],[40.0,0.0],[47.124,0.0666667],[50.0,0.0],[7.854,0.1],[50.0,0.0],[23.562,-0.1],[40.0,0.0],[62.832,0.05],[40.0,0.0],[47.124,-0.0666667],[11.781,0.0666667],[60.0,0.0],[23.562,-0.0333333],[64.181,0.0],[23.562,-0.0333333],[30.0,0.0],[15.708,-0.05],[50.0,0.0],[52.36,-0.05],[50.0,0.0],[52.36,0.05],[65.268,0.0]],"turn":-6.28319,"width":10.0,"z":[[0.0,0.0],[159.27,0.0],[163.758,-0.0111],[168.246,-0.0397],[172.734,-0.0787],[177.222,-0.1213],[181.71,-0.1603],[186.198,-0.1889],[190.686,-0.2],[222.102,-0.2],[226.59,-0.1889],[231.078,-0.1603],[235.566,-0.1213],[240.054,-0.0787],[244.542,-0.0397],[249.03,-0.0111],[253.518,0.0],[1412.897,0.0]]},
"oval/a-speedway": {"copyright":"(C) 2000 by Eric Espie","len":1908.319,"segs":[[250.0,0.0],[157.08,0.01],[140.0,0.0],[157.08,0.01],[500.0,0.0],[157.08,0.01],[140.0,0.0],[157.08,0.01],[250.0,0.0]],"turn":6.28319,"width":25.0,"z":[[0.0,0.0],[704.159,0.0],[711.972,-0.0031],[719.784,-0.0122],[727.597,-0.0269],[735.409,-0.0468],[743.222,-0.0715],[751.034,-0.1005],[758.847,-0.1336],[766.659,-0.1702],[774.472,-0.2101],[782.284,-0.2527],[790.097,-0.2977],[797.909,-0.3447],[805.722,-0.3933],[813.534,-0.4431],[821.347,-0.4937],[836.972,-0.5957],[844.784,-0.6463],[852.597,-0.6961],[860.409,-0.7447],[868.222,-0.7918],[876.034,-0.8368],[883.847,-0.8794],[891.659,-0.9192],[899.472,-0.9559],[907.284,-0.9889],[915.097,-1.018],[922.909,-1.0426],[930.722,-1.0625],[938.534,-1.0772],[946.347,-1.0863],[954.159,-1.0894],[961.972,-1.0863],[969.784,-1.0772],[977.597,-1.0625],[985.409,-1.0426],[993.222,-1.018],[1001.034,-0.9889],[1008.847,-0.9559],[1016.659,-0.9192],[1024.472,-0.8794],[1032.284,-0.8368],[1040.097,-0.7918],[1047.909,-0.7447],[1055.722,-0.6961],[1063.534,-0.6463],[1071.347,-0.5957],[1086.972,-0.4937],[1094.784,-0.4431],[1102.597,-0.3933],[1110.409,-0.3447],[1118.222,-0.2977],[1126.034,-0.2527],[1133.847,-0.2101],[1141.659,-0.1702],[1149.472,-0.1336],[1157.284,-0.1005],[1165.097,-0.0715],[1172.909,-0.0468],[1180.722,-0.0269],[1188.534,-0.0122],[1196.347,-0.0031],[1204.159,0.0],[1908.319,0.0]]},
"oval/b-speedway": {"copyright":"(C) 2000 by Eric Espie","len":3999.115,"segs":[[300.0,0.0],[209.44,0.0025],[314.159,0.00333333],[209.44,0.0025],[600.0,0.0],[209.44,0.0025],[314.159,0.00333333],[209.44,0.0025],[600.0,0.0],[209.44,0.0025],[314.159,0.00333333],[209.44,0.0025],[300.0,0.0]],"turn":6.28319,"width":30.0,"z":[[0.0,0.0],[300.0,0.0],[309.973,0.0256],[319.947,0.0989],[329.92,0.2149],[339.893,0.3687],[349.867,0.5551],[359.84,0.7692],[369.813,1.0059],[379.786,1.2602],[389.76,1.5271],[399.733,1.8015],[409.706,2.0785],[419.68,2.3529],[429.653,2.6198],[439.626,2.8741],[449.6,3.1108],[459.573,3.3249],[469.546,3.5113],[479.52,3.6651],[489.493,3.7811],[499.466,3.8544],[509.44,3.88],[823.599,3.88],[833.572,3.8544],[843.545,3.7811],[853.519,3.6651],[863.492,3.5113],[873.465,3.3249],[883.439,3.1108],[893.412,2.8741],[903.385,2.6198],[913.359,2.3529],[923.332,2.0785],[933.305,1.8015],[943.278,1.5271],[953.252,1.2602],[963.225,1.0059],[973.198,0.7692],[983.172,0.5551],[993.145,0.3687],[1003.118,0.2149],[1013.092,0.0989],[1023.065,0.0256],[1033.038,0.0],[1633.038,0.0],[1643.012,0.0256],[1652.985,0.0989],[1662.958,0.2149],[1672.932,0.3687],[1682.905,0.5551],[1692.878,0.7692],[1702.851,1.0059],[1712.825,1.2602],[1722.798,1.5271],[1732.771,1.8015],[1742.745,2.0785],[1752.718,2.3529],[1762.691,2.6198],[1772.665,2.8741],[1782.638,3.1108],[1792.611,3.3249],[1802.585,3.5113],[1812.558,3.6651],[1822.531,3.7811],[1832.504,3.8544],[1842.478,3.88],[2156.637,3.88],[2166.61,3.8544],[2176.584,3.7811],[2186.557,3.6651],[2196.53,3.5113],[2206.504,3.3249],[2216.477,3.1108],[2226.45,2.8741],[2236.424,2.6198],[2246.397,2.3529],[2256.37,2.0785],[2266.343,1.8015],[2276.317,1.5271],[2286.29,1.2602],[2296.263,1.0059],[2306.237,0.7692],[2316.21,0.5551],[2326.183,0.3687],[2336.157,0.2149],[2346.13,0.0989],[2356.103,0.0256],[2366.077,0.0],[2966.077,0.0],[2976.05,0.0256],[2986.023,0.0989],[2995.997,0.2149],[3005.97,0.3687],[3015.943,0.5551],[3025.916,0.7692],[3035.89,1.0059],[3045.863,1.2602],[3055.836,1.5271],[3065.81,1.8015],[3075.783,2.0785],[3085.756,2.3529],[3095.73,2.6198],[3105.703,2.8741],[3115.676,3.1108],[3125.65,3.3249],[3135.623,3.5113],[3145.596,3.6651],[3155.569,3.7811],[3165.543,3.8544],[3175.516,3.88],[3489.675,3.88],[3499.649,3.8544],[3509.622,3.7811],[3519.595,3.6651],[3529.569,3.5113],[3539.542,3.3249],[3549.515,3.1108],[3559.489,2.8741],[3569.462,2.6198],[3579.435,2.3529],[3589.408,2.0785],[3599.382,1.8015],[3609.355,1.5271],[3619.328,1.2602],[3629.302,1.0059],[3639.275,0.7692],[3649.248,0.5551],[3659.222,0.3687],[3669.195,0.2149],[3679.168,0.0989],[3689.142,0.0256],[3699.115,0.0],[3999.115,0.0]]},
"oval/c-speedway": {"copyright":"(C) 2000 by Eric Espie","len":3294.395,"segs":[[300.0,0.0],[209.44,0.0025],[628.319,0.00333333],[209.44,0.0025],[600.0,0.0],[209.44,0.0025],[628.319,0.00333333],[209.44,0.0025],[300.0,0.0]],"turn":6.28319,"width":30.0,"z":[[0.0,0.0],[300.0,0.0],[309.973,0.0256],[319.947,0.0989],[329.92,0.2149],[339.893,0.3687],[349.867,0.5551],[359.84,0.7692],[369.813,1.0059],[379.786,1.2602],[389.76,1.5271],[399.733,1.8015],[409.706,2.0785],[419.68,2.3529],[429.653,2.6198],[439.626,2.8741],[449.6,3.1108],[459.573,3.3249],[469.546,3.5113],[479.52,3.6651],[489.493,3.7811],[499.466,3.8544],[509.44,3.88],[1137.758,3.88],[1147.731,3.8544],[1157.705,3.7811],[1167.678,3.6651],[1177.651,3.5113],[1187.625,3.3249],[1197.598,3.1108],[1207.571,2.8741],[1217.545,2.6198],[1227.518,2.3529],[1237.491,2.0785],[1247.464,1.8015],[1257.438,1.5271],[1267.411,1.2602],[1277.384,1.0059],[1287.358,0.7692],[1297.331,0.5551],[1307.304,0.3687],[1317.278,0.2149],[1327.251,0.0989],[1337.224,0.0256],[1347.198,0.0],[1947.198,0.0],[1957.171,0.0256],[1967.144,0.0989],[1977.117,0.2149],[1987.091,0.3687],[1997.064,0.5551],[2007.037,0.7692],[2017.011,1.0059],[2026.984,1.2602],[2036.957,1.5271],[2046.931,1.8015],[2056.904,2.0785],[2066.877,2.3529],[2076.851,2.6198],[2086.824,2.8741],[2096.797,3.1108],[2106.771,3.3249],[2116.744,3.5113],[2126.717,3.6651],[2136.69,3.7811],[2146.664,3.8544],[2156.637,3.88],[2784.956,3.88],[2794.929,3.8544],[2804.902,3.7811],[2814.876,3.6651],[2824.849,3.5113],[2834.822,3.3249],[2844.795,3.1108],[2854.769,2.8741],[2864.742,2.6198],[2874.715,2.3529],[2884.689,2.0785],[2894.662,1.8015],[2904.635,1.5271],[2914.609,1.2602],[2924.582,1.0059],[2934.555,0.7692],[2944.529,0.5551],[2954.502,0.3687],[2964.475,0.2149],[2974.448,0.0989],[2984.422,0.0256],[2994.395,0.0],[3294.395,0.0]]},
"oval/d-speedway": {"copyright":"(C) 2000 by Eric Espie","len":3427.433,"segs":[[300.0,0.0],[209.44,0.0025],[314.159,0.00333333],[418.879,0.0025],[942.478,0.00111111],[418.879,0.0025],[314.159,0.00333333],[209.44,0.0025],[300.0,0.0]],"turn":6.28319,"width":30.0,"z":[[0.0,0.0],[3427.433,0.0]]},
"oval/e-speedway": {"copyright":"(C) 2000 by Eric Espie","len":4103.835,"segs":[[300.0,0.0],[209.44,0.0025],[157.08,0.00333333],[209.44,0.0025],[300.0,0.0],[209.44,0.0025],[157.08,0.00333333],[209.44,0.0025],[600.0,0.0],[209.44,0.0025],[157.08,0.00333333],[209.44,0.0025],[300.0,0.0],[209.44,0.0025],[157.08,0.00333333],[209.44,0.0025],[300.0,0.0]],"turn":6.28319,"width":30.0,"z":[[0.0,0.0],[4103.835,0.0]]},
"oval/e-track-5": {"copyright":"(C) 2000 by Eric Espie","len":1621.73,"segs":[[100.0,0.0],[231.256,0.01],[148.353,-0.01],[231.256,0.01],[200.0,0.0],[231.256,0.01],[148.353,-0.01],[231.256,0.01],[100.0,0.0]],"turn":6.28319,"width":20.0,"z":[[0.0,0.0],[100.0,0.0],[104.818,-0.0051],[109.636,-0.0197],[114.454,-0.043],[119.271,-0.0741],[124.089,-0.1121],[128.907,-0.1562],[133.725,-0.2056],[138.543,-0.2593],[143.361,-0.3164],[148.178,-0.3762],[152.996,-0.4376],[162.632,-0.5624],[167.45,-0.6238],[172.268,-0.6836],[177.085,-0.7407],[181.903,-0.7944],[186.721,-0.8437],[191.539,-0.8879],[196.357,-0.9259],[201.175,-0.957],[205.992,-0.9803],[210.81,-0.9949],[215.628,-1.0],[220.446,-0.9949],[225.264,-0.9803],[230.082,-0.957],[234.899,-0.9259],[239.717,-0.8879],[244.535,-0.8438],[249.353,-0.7944],[254.171,-0.7407],[258.989,-0.6836],[263.806,-0.6238],[268.624,-0.5624],[278.26,-0.4376],[283.078,-0.3762],[287.896,-0.3164],[292.713,-0.2593],[297.531,-0.2056],[302.349,-0.1562],[307.167,-0.1121],[311.985,-0.0741],[316.803,-0.043],[321.62,-0.0197],[326.438,-0.0051],[331.256,0.0],[336.201,-0.0064],[341.146,-0.0243],[346.091,-0.052],[351.037,-0.0877],[355.982,-0.1296],[360.927,-0.176],[365.872,-0.225],[370.817,-0.275],[375.762,-0.324],[380.707,-0.3704],[385.652,-0.4123],[390.597,-0.448],[395.542,-0.4757],[400.488,-0.4936],[405.433,-0.5],[410.378,-0.4936],[415.323,-0.4757],[420.268,-0.448],[425.213,-0.4123],[430.158,-0.3704],[435.103,-0.324],[440.048,-0.275],[444.993,-0.225],[449.939,-0.176],[454.884,-0.1296],[459.829,-0.0877],[464.774,-0.052],[469.719,-0.0243],[474.664,-0.0064],[479.609,0.0],[484.427,-0.0051],[489.245,-0.0197],[494.063,-0.043],[498.88,-0.0741],[503.698,-0.1121],[508.516,-0.1562],[513.334,-0.2056],[518.152,-0.2593],[522.97,-0.3164],[527.787,-0.3762],[532.605,-0.4376],[542.241,-0.5624],[547.059,-0.6238],[551.877,-0.6836],[556.694,-0.7407],[561.512,-0.7944],[566.33,-0.8437],[571.148,-0.8879],[575.966,-0.9259],[580.784,-0.957],[585.602,-0.9803],[590.419,-0.9949],[595.237,-1.0],[600.055,-0.9949],[604.873,-0.9803],[609.691,-0.957],[614.509,-0.9259],[619.326,-0.8879],[624.144,-0.8438],[628.962,-0.7944],[633.78,-0.7407],[638.598,-0.6836],[643.416,-0.6238],[648.233,-0.5624],[657.869,-0.4376],[662.687,-0.3762],[667.505,-0.3164],[672.323,-0.2593],[677.14,-0.2056],[681.958,-0.1562],[686.776,-0.1121],[691.594,-0.0741],[696.412,-0.043],[701.23,-0.0197],[706.047,-0.0051],[710.865,0.0],[910.865,0.0],[915.683,-0.0051],[920.501,-0.0197],[925.319,-0.043],[930.137,-0.0741],[934.954,-0.1121],[939.772,-0.1562],[944.59,-0.2056],[949.408,-0.2593],[954.226,-0.3164],[959.044,-0.3762],[963.861,-0.4376],[973.497,-0.5624],[978.315,-0.6238],[983.133,-0.6836],[987.951,-0.7407],[992.768,-0.7944],[997.586,-0.8437],[1002.404,-0.8879],[1007.222,-0.9259],[1012.04,-0.957],[1016.858,-0.9803],[1021.675,-0.9949],[1026.493,-1.0],[1031.311,-0.9949],[1036.129,-0.9803],[1040.947,-0.957],[1045.765,-0.9259],[1050.582,-0.8879],[1055.4,-0.8438],[1060.218,-0.7944],[1065.036,-0.7407],[1069.854,-0.6836],[1074.672,-0.6238],[1079.489,-0.5624],[1089.125,-0.4376],[1093.943,-0.3762],[1098.761,-0.3164],[1103.579,-0.2593],[1108.397,-0.2056],[1113.214,-0.1562],[1118.032,-0.1121],[1122.85,-0.0741],[1127.668,-0.043],[1132.486,-0.0197],[1137.304,-0.0051],[1142.121,0.0],[1147.066,-0.0064],[1152.012,-0.0243],[1156.957,-0.052],[1161.902,-0.0877],[1166.847,-0.1296],[1171.792,-0.176],[1176.737,-0.225],[1181.682,-0.275],[1186.627,-0.324],[1191.572,-0.3704],[1196.517,-0.4123],[1201.463,-0.448],[1206.408,-0.4757],[1211.353,-0.4936],[1216.298,-0.5],[1221.243,-0.4936],[1226.188,-0.4757],[1231.133,-0.448],[1236.078,-0.4123],[1241.023,-0.3704],[1245.968,-0.324],[1250.914,-0.275],[1255.859,-0.225],[1260.804,-0.176],[1265.749,-0.1296],[1270.694,-0.0877],[1275.639,-0.052],[1280.584,-0.0243],[1285.529,-0.0064],[1290.474,0.0],[1295.292,-0.0051],[1300.11,-0.0197],[1304.928,-0.043],[1309.746,-0.0741],[1314.564,-0.1121],[1319.381,-0.1562],[1324.199,-0.2056],[1329.017,-0.2593],[1333.835,-0.3164],[1338.653,-0.3762],[1343.471,-0.4376],[1353.106,-0.5624],[1357.924,-0.6238],[1362.742,-0.6836],[1367.56,-0.7407],[1372.378,-0.7944],[1377.195,-0.8437],[1382.013,-0.8879],[1386.831,-0.9259],[1391.649,-0.957],[1396.467,-0.9803],[1401.285,-0.9949],[1406.102,-1.0],[1410.92,-0.9949],[1415.738,-0.9803],[1420.556,-0.957],[1425.374,-0.9259],[1430.192,-0.8879],[1435.009,-0.8438],[1439.827,-0.7944],[1444.645,-0.7407],[1449.463,-0.6836],[1454.281,-0.6238],[1459.099,-0.5624],[1468.734,-0.4376],[1473.552,-0.3762],[1478.37,-0.3164],[1483.188,-0.2593],[1488.006,-0.2056],[1492.823,-0.1562],[1497.641,-0.1121],[1502.459,-0.0741],[1507.277,-0.043],[1512.095,-0.0197],[1516.913,-0.0051],[1521.73,0.0],[1621.73,0.0]]},
"oval/f-speedway": {"copyright":"(C) 2000 by Eric Espie","len":3703.835,"segs":[[300.0,0.0],[209.44,0.0025],[157.08,0.00333333],[209.44,0.0025],[100.0,0.0],[209.44,0.0025],[157.08,0.00333333],[209.44,0.0025],[600.0,0.0],[209.44,0.0025],[157.08,0.00333333],[209.44,0.0025],[100.0,0.0],[209.44,0.0025],[157.08,0.00333333],[209.44,0.0025],[300.0,0.0]],"turn":6.28319,"width":30.0,"z":[[0.0,0.0],[3703.835,0.0]]},
"oval/g-speedway": {"copyright":"(C) 2000 by Eric Espie","len":2977.593,"segs":[[300.0,0.0],[157.08,0.00333333],[261.799,0.004],[261.799,0.00333333],[1016.236,0.00137396],[261.799,0.00333333],[261.799,0.004],[157.08,0.00333333],[300.0,0.0]],"turn":6.28319,"width":30.0,"z":[[0.0,0.0],[2977.593,0.0]]},
"oval/michigan": {"copyright":"(C) 2000-2006 by Eric Espie, Bernhard Wymann","len":2311.785,"segs":[[356.318,0.0016654],[168.128,0.00186857],[267.605,0.00834819],[727.673,0.0],[267.605,0.00834819],[168.128,0.00186857],[356.328,0.00166535]],"turn":6.28319,"width":18.0,"z":[[0.0,0.762],[356.318,0.762],[370.328,0.771],[384.339,0.7959],[398.35,0.8334],[412.36,0.8805],[426.371,0.934],[454.392,1.0472],[468.403,1.1007],[482.414,1.1478],[496.424,1.1853],[510.435,1.2102],[524.446,1.2192],[792.051,1.2192],[806.961,1.1987],[821.872,1.1415],[836.782,1.0544],[851.692,0.944],[866.602,0.8169],[881.512,0.6798],[896.423,0.5394],[911.333,0.4023],[926.243,0.2752],[941.153,0.1648],[956.064,0.0777],[970.974,0.0205],[985.884,0.0],[1325.884,0.0],[1340.795,0.0205],[1355.706,0.0777],[1370.616,0.1648],[1385.527,0.2752],[1400.438,0.4023],[1415.349,0.5394],[1430.259,0.6798],[1445.17,0.8169],[1460.081,0.944],[1474.992,1.0544],[1489.902,1.1415],[1504.813,1.1987],[1519.724,1.2192],[1787.329,1.2192],[1797.219,1.2146],[1807.109,1.2017],[1816.999,1.1815],[1826.889,1.1552],[1836.779,1.1238],[1846.669,1.0885],[1856.558,1.0505],[1866.448,1.0107],[1876.338,0.9705],[1886.228,0.9307],[1896.118,0.8927],[1906.008,0.8574],[1915.898,0.826],[1925.788,0.7997],[1935.678,0.7795],[1945.567,0.7666],[1955.457,0.762],[2311.785,0.762]]},
"road/aalborg": {"copyright":"(C) 2000-2005 by Eric Espie, Bernhard Wymann","len":2587.545,"segs":[[179.941,0.0],[15.959,-0.082021],[91.44,0.0],[50.272,-0.00520768],[27.432,0.0],[23.939,0.0656168],[68.58,0.0],[35.908,-0.0656168],[45.72,0.0],[19.151,-0.082021],[28.727,0.0273403],[6.096,0.0],[19.151,0.082021],[18.387,0.0],[25.535,0.0273403],[95.756,-0.00364538],[36.576,0.0],[28.727,-0.0546807],[295.167,-0.00159652],[98.15,-0.00266735],[146.304,0.0],[19.151,-0.082021],[27.432,0.0],[86.18,-0.00607563],[36.576,0.0],[58.092,0.015623],[23.939,0.0656168],[192.024,0.0],[55.326,-0.0252372],[26.599,-0.0656168],[25.269,0.0656168],[54.864,0.0],[102.937,-0.00762986],[30.48,0.0],[36.627,0.00810084],[60.96,0.0],[45.484,-0.0656168],[48.768,0.0],[121.486,0.0149412],[178.434,0.0]],"turn":-6.28319,"width":10.0,"z":[[0.0,0.0],[8.571,-0.0297],[17.143,-0.1155],[25.714,-0.2519],[34.286,-0.4338],[42.857,-0.656],[51.429,-0.9131],[60.0,-1.2],[68.571,-1.5114],[77.143,-1.842],[85.714,-2.1866],[94.286,-2.5399],[102.857,-2.8968],[111.429,-3.2519],[120.0,-3.6],[128.563,-3.9513],[137.126,-4.306],[145.689,-4.6433],[154.252,-4.9421],[162.815,-5.1815],[171.378,-5.3406],[179.941,-5.3982],[388.983,-5.3982],[397.556,-5.4585],[406.128,-5.6233],[414.701,-5.8684],[423.273,-6.1698],[431.846,-6.5033],[440.418,-6.8448],[448.991,-7.1703],[457.563,-7.4556],[593.166,-11.5237],[1376.069,-11.5237],[1381.556,-11.4052],[1387.042,-11.1024],[1392.528,-10.6942],[1398.015,-10.2596],[1403.501,-9.8778],[1489.681,-4.707],[1494.906,-4.4159],[1500.132,-4.1695],[1505.357,-3.968],[1510.582,-3.8112],[1515.807,-3.6993],[1521.032,-3.6321],[1526.257,-3.6097],[2238.857,-3.6097],[2244.276,-3.6431],[2249.695,-3.7328],[2255.113,-3.8626],[2260.532,-4.0164],[2265.951,-4.1783],[2271.369,-4.3322],[2276.788,-4.462],[2282.207,-4.5516],[2287.625,-4.5851],[2293.41,-4.6091],[2299.195,-4.6779],[2304.98,-4.7869],[2310.765,-4.9314],[2316.55,-5.1065],[2322.335,-5.3076],[2328.121,-5.5299],[2333.906,-5.7688],[2339.691,-6.0195],[2345.476,-6.2773],[2351.261,-6.5374],[2357.046,-6.7952],[2362.831,-7.0459],[2368.616,-7.2847],[2374.401,-7.5071],[2380.186,-7.7082],[2385.971,-7.8833],[2391.756,-8.0277],[2397.541,-8.1368],[2403.326,-8.2056],[2409.111,-8.2296],[2467.545,-8.2296],[2476.117,-8.1097],[2484.688,-7.7738],[2493.259,-7.2579],[2501.831,-6.5981],[2510.402,-5.8303],[2518.974,-4.9906],[2536.117,-3.2391],[2544.688,-2.3993],[2553.259,-1.6315],[2561.831,-0.9717],[2570.402,-0.4559],[2578.974,-0.12],[2587.545,0.0]]},
"road/alpine-1": {"copyright":"(C) 2002 by Eric Espi\ufffd","len":6355.642,"segs":[[356.489,0.0],[4.996,-0.01],[4.996,-0.0104294],[4.996,-0.0108974],[4.996,-0.0114094],[4.996,-0.0119718],[4.996,-0.0125926],[4.996,-0.0132813],[4.996,-0.0140496],[4.996,-0.0149123],[4.996,-0.0158879],[4.996,-0.017],[4.996,-0.0182796],[4.996,-0.0197674],[4.996,-0.021519],[4.996,-0.0236111],[4.996,-0.0261538],[4.996,-0.0293103],[4.996,-0.0333333],[5.111,-0.0333333],[5.111,-0.0289474],[5.111,-0.0255814],[5.111,-0.0229167],[5.111,-0.0207547],[5.111,-0.0189655],[5.111,-0.0174603],[5.111,-0.0161765],[5.111,-0.0150685],[5.111,-0.0141026],[5.111,-0.013253],[5.111,-0.0125],[6.981,-0.025],[122.173,0.005],[62.832,-0.0125],[100.0,0.0],[24.435,0.025],[87.266,-0.002],[13.963,0.025],[8.727,-0.02],[73.304,0.0333333],[104.72,0.00166667],[4.884,-0.0333333],[4.884,-0.0269231],[4.884,-0.0225806],[4.884,-0.0194444],[4.884,-0.0170732],[4.884,-0.0152174],[4.884,-0.0137255],[4.884,-0.0125],[4.133,0.0125],[4.133,0.0103774],[4.133,0.00887097],[4.133,0.00774648],[4.133,0.006875],[4.133,0.00617978],[4.133,0.00561224],[4.133,0.00514019],[4.133,0.00474138],[4.133,0.0044],[4.133,0.00410448],[4.133,0.00384615],[4.133,0.00361842],[4.133,0.00341615],[4.133,0.00323529],[4.133,0.00307263],[4.133,0.00292553],[4.133,0.00279188],[4.133,0.0026699],[4.133,0.00255814],[4.133,0.00245536],[4.133,0.00236052],[4.133,0.00227273],[4.133,0.00219124],[4.133,0.00211538],[4.133,0.00204461],[4.133,0.00197842],[4.133,0.00191638],[4.133,0.00185811],[4.133,0.00180328],[4.133,0.00175159],[4.133,0.00170279],[4.133,0.00165663],[4.133,0.0016129],[4.133,0.00157143],[4.133,0.00153203],[4.133,0.00149457],[4.133,0.00145889],[4.133,0.00142487],[4.133,0.00139241],[4.133,0.00136139],[4.133,0.00133172],[4.133,0.00130332],[4.133,0.0012761],[4.133,0.00125],[5.236,0.0333333],[4.909,-0.01],[4.909,-0.0109589],[4.909,-0.0121212],[4.909,-0.0135593],[4.909,-0.0153846],[4.909,-0.0177778],[4.909,-0.0210526],[4.909,-0.0258065],[56.918,-0.0333333],[4.886,-0.025],[4.886,-0.02],[4.886,-0.0166667],[4.886,-0.0142857],[4.886,-0.0125],[4.886,-0.0111111],[4.886,-0.01],[34.907,0.01],[5.452,-0.0125],[5.452,-0.0117647],[5.452,-0.0111111],[5.452,-0.0105263],[5.452,-0.01],[5.452,-0.00952381],[5.452,-0.00909091],[5.452,-0.00869565],[5.452,-0.00833333],[5.452,-0.008],[5.452,-0.00769231],[5.452,-0.00740741],[5.452,-0.00714286],[5.452,-0.00689655],[5.452,-0.00666667],[5.452,-0.00645161],[5.452,-0.00625],[5.452,-0.00606061],[5.452,-0.00588235],[5.452,-0.00571429],[5.452,-0.00555556],[5.452,-0.00540541],[5.452,-0.00526316],[5.452,-0.00512821],[5.452,-0.005],[4.565,0.00333333],[4.565,0.00344828],[4.565,0.00357143],[4.565,0.0037037],[4.565,0.00384615],[4.565,0.004],[4.565,0.00416667],[4.565,0.00434783],[4.565,0.00454545],[4.565,0.0047619],[4.565,0.005],[4.565,0.00526316],[4.565,0.00555556],[4.565,0.00588235],[4.565,0.00625],[4.565,0.00666667],[4.565,0.00714286],[4.565,0.00769231],[4.565,0.00833333],[4.565,0.00909091],[4.565,0.01],[4.565,0.0111111],[4.565,0.0125],[4.565,0.0142857],[4.565,0.0166667],[4.565,0.02],[50.0,0.0],[20.944,-0.0166667],[67.759,0.0333333],[4.927,0.0264706],[4.927,0.0219512],[4.927,0.01875],[4.927,0.0163636],[4.927,0.0145161],[4.927,0.0130435],[4.927,0.0118421],[4.927,0.0108434],[4.927,0.01],[15.708,0.0333333],[5.252,-0.01],[5.252,-0.00928571],[5.252,-0.00866667],[5.252,-0.008125],[5.252,-0.00764706],[5.252,-0.00722222],[5.252,-0.00684211],[5.252,-0.0065],[5.252,-0.00619048],[5.252,-0.00590909],[5.252,-0.00565217],[5.252,-0.00541667],[5.252,-0.0052],[5.252,-0.005],[5.252,-0.00481481],[5.252,-0.00464286],[5.252,-0.00448276],[5.252,-0.00433333],[5.252,-0.00419355],[5.252,-0.0040625],[5.252,-0.00393939],[5.252,-0.00382353],[5.252,-0.00371429],[5.252,-0.00361111],[5.252,-0.00351351],[5.252,-0.00342105],[5.252,-0.00333333],[10.472,-0.0333333],[196.35,0.00666667],[4.996,-0.01],[4.996,-0.0104294],[4.996,-0.0108974],[4.996,-0.0114094],[4.996,-0.0119718],[4.996,-0.0125926],[4.996,-0.0132813],[4.996,-0.0140496],[4.996,-0.0149123],[4.996,-0.0158879],[4.996,-0.017],[4.996,-0.0182796],[4.996,-0.0197674],[4.996,-0.021519],[4.996,-0.0236111],[4.996,-0.0261538],[4.996,-0.0293103],[4.996,-0.0333333],[31.416,-0.05],[24.435,-0.0142857],[50.0,0.0],[23.562,0.0333333],[125.664,-0.0111111],[3.788,0.0025],[3.788,0.00254712],[3.788,0.00259605],[3.788,0.0026469],[3.788,0.00269978],[3.788,0.00275482],[3.788,0.00281215],[3.788,0.00287191],[3.788,0.00293427],[3.788,0.0029994],[3.788,0.00306748],[3.788,0.00313873],[3.788,0.00321337],[3.788,0.00329164],[3.788,0.00337382],[3.788,0.00346021],[3.788,0.00355114],[3.788,0.00364697],[3.788,0.00374813],[3.788,0.00385505],[3.788,0.00396825],[3.788,0.00408831],[3.788,0.00421585],[3.788,0.00435161],[3.788,0.0044964],[3.788,0.00465116],[3.788,0.00481696],[3.788,0.004995],[3.788,0.00518672],[3.788,0.00539374],[3.788,0.00561798],[3.788,0.00586166],[3.788,0.00612745],[3.788,0.00641849],[3.788,0.00673854],[3.788,0.0070922],[3.788,0.00748503],[3.788,0.00792393],[3.788,0.00841751],[3.788,0.00897666],[3.788,0.00961538],[3.788,0.010352],[3.788,0.0112108],[3.788,0.0122249],[3.788,0.0134409],[3.788,0.0149254],[3.788,0.0167785],[3.788,0.0191571],[3.788,0.0223214],[3.788,0.026738],[3.788,0.0333333],[4.321,-0.025],[4.321,-0.0207792],[4.321,-0.0177778],[4.321,-0.015534],[4.321,-0.0137931],[4.321,-0.0124031],[4.321,-0.0112676],[4.321,-0.0103226],[4.321,-0.00952381],[4.321,-0.00883978],[4.321,-0.00824742],[4.321,-0.00772947],[4.321,-0.00727273],[4.321,-0.00686695],[4.321,-0.00650407],[4.321,-0.00617761],[4.321,-0.00588235],[4.321,-0.00561404],[4.321,-0.00536913],[4.321,-0.00514469],[4.321,-0.00493827],[4.321,-0.00474777],[4.321,-0.00457143],[4.321,-0.00440771],[4.321,-0.00425532],[4.321,-0.00411311],[4.321,-0.0039801],[4.321,-0.00385542],[4.321,-0.00373832],[4.321,-0.00362812],[4.321,-0.00352423],[4.321,-0.00342612],[4.321,-0.00333333],[18.326,-0.0333333],[50.0,0.0],[26.18,0.02],[69.813,0.0025],[20.944,-0.025],[87.266,-0.002],[43.633,-0.02],[10.472,-0.0333333],[5.206,0.01],[5.206,0.0104167],[5.206,0.0108696],[5.206,0.0113636],[5.206,0.0119048],[5.206,0.0125],[41.888,0.025],[17.453,0.01],[61.087,-0.02],[83.776,0.00833333],[10.472,0.0333333],[57.596,-0.0166667],[354.337,0.0],[5.81,-0.004],[5.81,-0.00403509],[5.81,-0.0040708],[5.81,-0.00410714],[5.81,-0.00414414],[5.81,-0.00418182],[5.81,-0.00422018],[5.81,-0.00425926],[5.81,-0.00429907],[5.81,-0.00433962],[5.81,-0.00438095],[5.81,-0.00442308],[5.81,-0.00446602],[5.81,-0.0045098],[5.81,-0.00455446],[5.81,-0.0046],[5.81,-0.00464646],[5.81,-0.00469388],[5.81,-0.00474227],[5.81,-0.00479167],[5.81,-0.00484211],[5.81,-0.00489362],[5.81,-0.00494624],[5.81,-0.005],[5.81,-0.00505495],[5.81,-0.00511111],[5.81,-0.00516854],[5.81,-0.00522727],[5.81,-0.00528736],[5.81,-0.00534884],[5.81,-0.00541176],[5.81,-0.00547619],[5.81,-0.00554217],[5.81,-0.00560976],[5.81,-0.00567901],[5.81,-0.00575],[5.81,-0.00582278],[5.81,-0.00589744],[5.81,-0.00597403],[5.81,-0.00605263],[5.81,-0.00613333],[5.81,-0.00621622],[5.81,-0.00630137],[5.81,-0.00638889],[5.81,-0.00647887],[5.81,-0.00657143],[5.81,-0.00666667],[27.925,-0.0125],[139.626,0.005],[5.74,-0.005],[5.74,-0.00511364],[5.74,-0.00523256],[5.74,-0.00535714],[5.74,-0.0054878],[5.74,-0.005625],[5.74,-0.00576923],[5.74,-0.00592105],[5.74,-0.00608108],[5.74,-0.00625],[5.74,-0.00642857],[5.74,-0.00661765],[5.74,-0.00681818],[5.74,-0.00703125],[5.74,-0.00725806],[5.74,-0.0075],[5.74,-0.00775862],[5.74,-0.00803571],[5.74,-0.00833333],[80.0,0.0],[5.362,-0.01],[5.362,-0.00928571],[5.362,-0.00866667],[5.362,-0.008125],[5.362,-0.00764706],[5.362,-0.00722222],[5.362,-0.00684211],[5.362,-0.0065],[5.362,-0.00619048],[5.362,-0.00590909],[5.362,-0.00565217],[5.362,-0.00541667],[5.362,-0.0052],[5.362,-0.005],[130.9,0.00666667],[5.064,-0.0025],[5.064,-0.00259259],[5.064,-0.00269231],[5.064,-0.0028],[5.064,-0.00291667],[5.064,-0.00304348],[5.064,-0.00318182],[5.064,-0.00333333],[5.064,-0.0035],[5.064,-0.00368421],[5.064,-0.00388889],[5.064,-0.00411765],[5.064,-0.004375],[5.064,-0.00466667],[5.064,-0.005],[5.064,-0.00538462],[5.064,-0.00583333],[5.064,-0.00636364],[5.064,-0.007],[5.064,-0.00777778],[5.064,-0.00875],[5.064,-0.01],[157.08,-0.00333333],[83.776,-0.0166667],[52.36,-0.01],[20.944,-0.0166667],[78.54,-0.00666667],[5.031,0.00111111],[5.031,0.00112981],[5.031,0.00114914],[5.031,0.00116915],[5.031,0.00118987],[5.031,0.00121134],[5.031,0.0012336],[5.031,0.00125668],[5.031,0.00128065],[5.031,0.00130556],[5.031,0.00133144],[5.031,0.00135838],[5.031,0.00138643],[5.031,0.00141566],[5.031,0.00144615],[5.031,0.00147799],[5.031,0.00151125],[5.031,0.00154605],[5.031,0.00158249],[5.031,0.00162069],[5.031,0.00166078],[5.031,0.0017029],[5.031,0.00174721],[5.031,0.00179389],[5.031,0.00184314],[5.031,0.00189516],[5.031,0.00195021],[5.031,0.00200855],[5.031,0.00207048],[5.031,0.00213636],[5.031,0.00220657],[5.031,0.00228155],[5.031,0.00236181],[5.031,0.00244792],[5.031,0.00254054],[5.031,0.00264045],[5.031,0.00274854],[5.031,0.00286585],[5.031,0.00299363],[5.031,0.00313333],[5.031,0.00328671],[5.031,0.00345588],[5.031,0.00364341],[5.031,0.00385246],[5.031,0.00408696],[5.031,0.00435185],[5.031,0.00465347],[5.031,0.005],[5.859,0.0125],[5.859,0.012069],[5.859,0.0116667],[5.859,0.0112903],[5.859,0.0109375],[5.859,0.0106061],[5.859,0.0102941],[5.859,0.01],[122.173,-0.00285714],[20.944,-0.0166667],[122.173,0.00142857],[5.37,0.005],[5.37,0.00517241],[5.37,0.00535714],[5.37,0.00555556],[5.37,0.00576923],[5.37,0.006],[5.37,0.00625],[5.37,0.00652174],[5.37,0.00681818],[5.37,0.00714286],[5.37,0.0075],[5.37,0.00789474],[5.37,0.00833333],[5.37,0.00882353],[5.37,0.009375],[5.37,0.01],[5.37,0.0107143],[5.37,0.0115385],[5.37,0.0125],[31.416,0.025],[5.37,0.005],[5.37,0.00517241],[5.37,0.00535714],[5.37,0.00555556],[5.37,0.00576923],[5.37,0.006],[5.37,0.00625],[5.37,0.00652174],[5.37,0.00681818],[5.37,0.00714286],[5.37,0.0075],[5.37,0.00789474],[5.37,0.00833333],[5.37,0.00882353],[5.37,0.009375],[5.37,0.01],[5.37,0.0107143],[5.37,0.0115385],[5.37,0.0125],[31.416,0.025],[220.0,0.0]],"turn":-6.28319,"width":12.0,"z":[[0.0,0.0],[356.489,0.0],[361.485,0.0123],[366.481,0.0476],[371.477,0.104],[376.473,0.1793],[381.469,0.2714],[386.465,0.3782],[391.461,0.4976],[396.457,0.6275],[401.454,0.7658],[406.45,0.9104],[411.446,1.0592],[421.438,1.361],[426.434,1.5098],[431.43,1.6544],[436.426,1.7927],[441.422,1.9226],[446.418,2.042],[507.745,3.3859],[511.236,3.4819],[514.726,3.5954],[520.544,3.7645],[526.362,3.9233],[532.18,4.0727],[537.997,4.2133],[543.815,4.346],[549.633,4.4716],[555.451,4.5909],[561.268,4.7046],[567.086,4.8135],[572.904,4.9186],[578.722,5.0204],[584.539,5.1199],[590.357,5.2178],[601.993,5.4119],[607.81,5.5098],[613.628,5.6093],[619.446,5.7111],[625.264,5.8162],[631.082,5.9251],[636.899,6.0388],[699.731,7.2955],[705.614,7.4398],[711.496,7.6334],[717.378,7.8701],[723.261,8.1438],[729.143,8.4485],[735.025,8.7781],[740.908,9.1263],[746.79,9.4872],[752.672,9.8546],[758.555,10.2224],[764.437,10.5845],[770.319,10.9348],[776.202,11.2672],[782.084,11.5755],[787.966,11.8538],[793.849,12.0958],[799.731,12.2955],[804.618,12.4245],[809.505,12.5261],[814.392,12.6121],[819.279,12.6942],[824.166,12.7842],[829.984,12.9044],[835.801,13.0324],[841.619,13.1681],[847.437,13.3116],[853.255,13.4629],[859.072,13.6219],[864.89,13.7887],[870.708,13.9632],[876.526,14.1455],[882.343,14.3356],[888.161,14.5334],[893.979,14.7389],[899.797,14.9523],[905.614,15.1733],[911.432,15.4022],[920.741,15.7538],[925.395,15.9607],[1007.425,20.0622],[1013.243,20.3594],[1019.061,20.6684],[1024.879,20.9882],[1030.696,21.3177],[1036.514,21.6558],[1042.332,22.0014],[1048.15,22.3536],[1053.967,22.7111],[1059.785,23.0729],[1065.603,23.4379],[1071.421,23.8051],[1083.056,24.5417],[1088.874,24.9089],[1094.692,25.2739],[1100.51,25.6358],[1106.327,25.9933],[1112.145,26.3454],[1151.22,28.9372],[1155.353,29.2943],[1159.486,29.6489],[1163.619,30.0012],[1167.753,30.3513],[1171.886,30.6996],[1176.019,31.046],[1180.152,31.3909],[1184.285,31.7343],[1188.418,32.0765],[1192.551,32.4177],[1196.684,32.758],[1200.817,33.0975],[1204.95,33.4365],[1209.084,33.7752],[1217.35,34.4522],[1221.483,34.7909],[1225.616,35.1299],[1229.749,35.4695],[1233.882,35.8097],[1238.015,36.1509],[1242.148,36.4931],[1246.281,36.8365],[1250.414,37.1814],[1254.548,37.5278],[1258.681,37.8761],[1262.814,38.2263],[1266.947,38.5785],[1271.08,38.9331],[1275.213,39.2902],[1279.346,39.65],[1283.479,40.0125],[1287.612,40.3781],[1291.745,40.7468],[1295.878,41.119],[1300.012,41.4946],[1304.145,41.874],[1308.278,42.2573],[1312.411,42.6446],[1316.544,43.0362],[1320.677,43.4322],[1324.81,43.8328],[1328.943,44.2382],[1333.076,44.6486],[1337.209,45.064],[1342.445,45.4306],[1347.354,45.822],[1352.263,46.2051],[1362.081,46.9628],[1366.99,47.3458],[1371.899,47.7373],[1376.808,48.1414],[1381.717,48.5622],[1386.626,49.0041],[1392.516,49.4689],[1398.407,49.9245],[1404.297,50.3764],[1410.188,50.8302],[1416.078,51.2913],[1421.969,51.7653],[1427.859,52.2577],[1433.749,52.774],[1438.635,53.2907],[1443.521,53.8163],[1448.406,54.3454],[1453.292,54.8728],[1458.177,55.393],[1463.063,55.9009],[1467.948,56.391],[1472.834,56.8581],[1478.652,57.3154],[1490.287,58.2107],[1496.105,58.6681],[1501.923,59.1448],[1507.741,59.6506],[1644.05,72.8453],[1648.615,73.3827],[1653.18,73.9366],[1657.745,74.5055],[1662.31,75.0877],[1666.875,75.6818],[1671.44,76.2861],[1676.005,76.8991],[1680.57,77.5193],[1685.135,78.1449],[1689.7,78.7746],[1694.265,79.4067],[1698.83,80.0397],[1703.394,80.672],[1707.959,81.3021],[1712.524,81.9283],[1717.089,82.5491],[1721.654,83.163],[1726.219,83.7683],[1730.784,84.3636],[1735.349,84.9472],[1739.914,85.5177],[1744.479,86.0733],[1749.044,86.6126],[1753.609,87.1341],[1758.174,87.636],[1762.739,88.1169],[1768.295,88.5847],[1773.85,89.0936],[1779.406,89.6355],[1784.961,90.202],[1790.517,90.785],[1801.628,91.9674],[1807.184,92.5504],[1812.739,93.1169],[1896.515,101.4945],[1945.786,107.1668],[1956.258,108.2373],[1961.494,108.7376],[2103.298,122.8748],[2108.534,123.3591],[2113.77,123.8173],[2119.72,124.295],[2125.67,124.7761],[2131.62,125.26],[2137.57,125.7466],[2143.52,126.2355],[2149.47,126.7264],[2155.42,127.2189],[2161.37,127.7127],[2167.32,128.2075],[2173.27,128.7029],[2185.17,129.6945],[2191.12,130.1899],[2197.07,130.6847],[2203.02,131.1785],[2208.97,131.671],[2214.92,132.1619],[2220.87,132.6508],[2226.819,133.1374],[2232.769,133.6214],[2238.719,134.1024],[2244.669,134.5801],[2250.619,135.0543],[2256.569,135.5245],[2262.519,135.9904],[2268.469,136.4518],[2274.419,136.9082],[2280.369,137.3594],[2286.319,137.8051],[2292.269,138.2448],[2298.219,138.6783],[2304.169,139.1052],[2310.119,139.5252],[2315.115,139.9253],[2320.111,140.3306],[2325.108,140.7401],[2330.104,141.1527],[2335.1,141.5675],[2345.092,142.399],[2350.088,142.8138],[2355.084,143.2264],[2360.08,143.6359],[2365.076,144.0412],[2370.072,144.4413],[2375.068,144.835],[2380.064,145.2214],[2385.06,145.5994],[2390.056,145.9679],[2395.053,146.3259],[2400.049,146.6724],[2405.285,146.9938],[2415.757,147.6541],[2420.993,147.9755],[2426.229,148.2795],[2431.465,148.5573],[2436.351,148.8173],[2441.238,149.0929],[2446.125,149.3607],[2451.012,149.5973],[2455.899,149.7791],[2461.455,149.9107],[2467.01,149.9807],[2472.566,150.0013],[2478.121,149.9848],[2483.677,149.9437],[2494.788,149.8367],[2500.344,149.7955],[2505.899,149.7791],[2511.79,149.7533],[2517.68,149.6907],[2523.571,149.6134],[2529.461,149.5434],[2535.445,149.478],[2541.429,149.402],[2547.413,149.3163],[2553.397,149.2216],[2559.381,149.1187],[2565.365,149.0085],[2571.349,148.8918],[2577.333,148.7695],[2583.317,148.6422],[2589.301,148.5108],[2595.285,148.3762],[2601.269,148.2392],[2607.253,148.1005],[2619.221,147.8215],[2625.205,147.6828],[2631.189,147.5458],[2637.173,147.4112],[2643.157,147.2798],[2649.141,147.1526],[2655.125,147.0302],[2658.912,146.9079],[2662.7,146.7766],[2666.488,146.6367],[2670.276,146.4883],[2674.063,146.3318],[2677.851,146.1674],[2681.639,145.9954],[2685.426,145.8161],[2689.214,145.6297],[2693.002,145.4365],[2696.79,145.2368],[2700.577,145.0309],[2704.365,144.819],[2708.153,144.6014],[2711.94,144.3783],[2715.728,144.1501],[2719.516,143.917],[2723.304,143.6793],[2727.091,143.4372],[2730.879,143.1911],[2734.667,142.9412],[2738.454,142.6877],[2742.242,142.431],[2746.03,142.1713],[2749.817,141.9089],[2753.605,141.644],[2757.393,141.377],[2761.181,141.108],[2764.968,140.8374],[2768.756,140.5655],[2772.544,140.2925],[2776.331,140.0187],[2780.119,139.7443],[2787.695,139.195],[2791.482,138.9206],[2795.27,138.6468],[2799.058,138.3738],[2802.845,138.1019],[2806.633,137.8313],[2810.421,137.5624],[2814.209,137.2953],[2817.996,137.0304],[2821.784,136.768],[2825.572,136.5083],[2829.359,136.2516],[2833.147,135.9981],[2836.935,135.7482],[2840.723,135.5021],[2844.51,135.26],[2848.298,135.0223],[2852.619,134.7816],[2856.939,134.5273],[2861.26,134.2601],[2865.58,133.9808],[2869.901,133.6898],[2874.222,133.3879],[2878.542,133.0756],[2882.863,132.7537],[2887.184,132.4228],[2891.504,132.0836],[2895.825,131.7366],[2900.146,131.3825],[2904.466,131.0219],[2908.787,130.6556],[2913.107,130.2841],[2917.428,129.9082],[2921.749,129.5283],[2926.069,129.1452],[2930.39,128.7596],[2934.711,128.372],[2939.031,127.9832],[2947.673,127.2042],[2951.993,126.8153],[2956.314,126.4277],[2960.635,126.0421],[2964.955,125.659],[2969.276,125.2792],[2973.596,124.9032],[2977.917,124.5317],[2982.238,124.1654],[2986.558,123.8049],[2990.879,123.4508],[2995.46,123.153],[3000.042,122.8094],[3004.623,122.4199],[3009.205,121.9847],[3085.385,114.3667],[3091.203,113.7752],[3097.02,113.1644],[3102.838,112.5341],[3108.656,111.8844],[3114.474,111.2154],[3120.291,110.527],[3126.109,109.8191],[3131.927,109.0919],[3137.745,108.3453],[3143.563,107.5793],[3149.38,106.7939],[3155.198,105.9891],[3160.434,105.2757],[3165.67,104.5754],[3170.906,103.8489],[3176.142,103.057],[3263.408,89.0943],[3268.863,88.2472],[3274.317,87.4444],[3279.771,86.6758],[3285.225,85.9309],[3290.679,85.1997],[3296.133,84.4719],[3301.588,83.7373],[3307.042,82.9857],[3312.278,82.3312],[3317.514,81.729],[3322.719,81.1327],[3327.925,80.5888],[3333.131,80.0797],[3343.542,79.0965],[3348.748,78.5874],[3354.732,78.0208],[3360.716,77.5079],[3366.7,77.0341],[3372.684,76.5846],[3378.668,76.145],[3384.652,75.7005],[3390.636,75.2364],[3396.453,74.8356],[3408.089,74.1892],[3413.642,73.8753],[3419.196,73.5962],[3424.749,73.3466],[3430.302,73.1208],[3435.856,72.9133],[3441.409,72.7187],[3446.962,72.5315],[3452.516,72.3461],[3458.069,72.157],[3463.622,71.9587],[3469.176,71.7458],[3475.16,71.5229],[3481.144,71.3305],[3487.127,71.1651],[3493.111,71.0228],[3499.095,70.9001],[3505.079,70.7932],[3511.063,70.6986],[3517.047,70.6125],[3523.031,70.5312],[3529.015,70.4513],[3534.999,70.3688],[3540.983,70.2803],[3546.967,70.182],[3552.951,70.0702],[3558.187,70.0048],[3563.423,69.9655],[3569.183,69.9189],[3574.942,69.8918],[3580.702,69.8809],[3586.462,69.8826],[3592.221,69.8935],[3597.981,69.9102],[3603.74,69.9292],[3609.5,69.9471],[3615.26,69.9603],[3621.019,69.9655],[3975.356,69.9655],[3981.166,69.963],[3986.976,69.9556],[3992.786,69.9435],[3998.596,69.9268],[4004.406,69.9057],[4010.216,69.8803],[4016.026,69.8509],[4021.836,69.8175],[4027.646,69.7803],[4033.456,69.7396],[4039.266,69.6954],[4045.076,69.6479],[4050.887,69.5973],[4056.697,69.5438],[4062.507,69.4874],[4068.317,69.4284],[4074.127,69.367],[4079.937,69.3032],[4085.747,69.2373],[4091.557,69.1694],[4097.367,69.0996],[4103.177,69.0282],[4108.987,68.9553],[4114.797,68.881],[4120.607,68.8056],[4126.417,68.7291],[4132.227,68.6518],[4138.037,68.5738],[4143.848,68.4952],[4149.658,68.4163],[4155.468,68.3371],[4161.278,68.2579],[4167.088,68.1788],[4172.898,68.0999],[4178.708,68.0215],[4184.518,67.9437],[4190.328,67.8667],[4196.138,67.7905],[4201.948,67.7154],[4207.758,67.6416],[4213.568,67.5692],[4219.378,67.4983],[4225.188,67.4292],[4230.998,67.3619],[4236.808,67.2967],[4242.619,67.2336],[4248.429,67.173],[4254.014,67.097],[4259.599,66.9898],[4265.184,66.8647],[4270.769,66.7351],[4276.354,66.6145],[4282.172,66.4934],[4287.989,66.3632],[4293.807,66.2245],[4299.625,66.078],[4305.443,65.9241],[4311.26,65.7636],[4317.078,65.5971],[4322.896,65.4251],[4328.714,65.2482],[4334.531,65.0671],[4340.349,64.8824],[4346.167,64.6946],[4351.985,64.5044],[4357.803,64.3124],[4363.62,64.1192],[4375.256,63.7316],[4381.074,63.5383],[4386.891,63.3463],[4392.709,63.1561],[4398.527,62.9684],[4404.345,62.7836],[4410.162,62.6026],[4415.98,62.4257],[4421.72,62.2433],[4427.461,62.0495],[4433.201,61.8453],[4438.941,61.6316],[4444.682,61.4095],[4450.422,61.1799],[4456.162,60.9437],[4461.903,60.7021],[4467.643,60.4558],[4473.383,60.206],[4479.124,59.9536],[4484.864,59.6995],[4490.604,59.4448],[4496.345,59.1905],[4502.085,58.9374],[4507.825,58.6866],[4513.566,58.439],[4519.306,58.1957],[4525.046,57.9577],[4605.046,54.7577],[4610.408,54.5255],[4615.77,54.2791],[4621.131,54.0201],[4626.493,53.7501],[4631.854,53.4711],[4637.216,53.1846],[4642.578,52.8923],[4647.939,52.5961],[4653.301,52.2976],[4658.662,51.9985],[4664.024,51.7005],[4669.386,51.4054],[4674.747,51.1149],[4680.109,50.8307],[4686.059,50.5384],[4692.009,50.2563],[4697.959,49.9835],[4703.909,49.7193],[4709.859,49.463],[4715.809,49.2138],[4721.759,48.971],[4727.709,48.7339],[4733.659,48.5017],[4739.609,48.2736],[4745.559,48.049],[4751.509,47.8271],[4757.459,47.6072],[4763.409,47.3885],[4769.359,47.1703],[4775.308,46.9519],[4781.258,46.7324],[4787.208,46.5113],[4793.158,46.2877],[4799.108,46.0608],[4805.058,45.8301],[4811.008,45.5947],[4922.41,40.3587],[5236.57,27.7923],[5242.18,27.5756],[5247.79,27.3733],[5253.4,27.1835],[5259.009,27.0046],[5264.619,26.8349],[5270.229,26.6726],[5275.839,26.516],[5281.449,26.3635],[5287.059,26.2132],[5292.669,26.0635],[5298.279,25.9127],[5303.889,25.759],[5309.499,25.6007],[5315.109,25.4361],[5556.601,16.7967],[5603.474,15.383],[5868.764,7.4243],[5970.787,4.1257],[6002.203,3.1832],[6007.573,3.0155],[6012.943,2.859],[6018.312,2.7128],[6023.682,2.5759],[6029.051,2.4474],[6034.421,2.3262],[6039.791,2.2114],[6045.16,2.1021],[6050.53,1.9972],[6055.9,1.8959],[6061.269,1.7971],[6066.639,1.7],[6072.009,1.6035],[6077.378,1.5067],[6082.748,1.4086],[6088.118,1.3082],[6093.487,1.2046],[6098.857,1.0969],[6104.226,0.9841],[6109.462,0.8881],[6114.698,0.8095],[6119.934,0.7484],[6125.17,0.7048],[6130.406,0.6786],[6135.642,0.6699],[6140.642,0.6203],[6145.642,0.4962],[6155.642,0.1737],[6160.642,0.0496],[6165.642,0.0],[6355.642,0.0]]},
"road/alpine-2": {"copyright":"(C) 2005 by Charalampos Alexopoulos","len":3773.582,"segs":[[320.0,0.0],[104.72,0.00666667],[146.608,0.0142857],[120.0,0.0],[69.813,-0.01],[34.907,0.01],[120.0,0.0],[122.173,-0.02],[220.0,0.0],[125.664,0.025],[150.0,0.0],[78.54,-0.02],[120.0,0.0],[78.54,0.02],[100.0,0.0],[52.36,0.02],[70.0,0.0],[62.832,0.025],[104.72,-0.025],[360.0,0.0],[31.416,0.05],[100.0,0.0],[61.087,0.02],[112.0,0.0],[43.633,0.02],[32.2,0.0],[34.907,-0.02],[91.0,0.0],[111.701,-0.0125],[49.5,0.0],[172.788,-0.00909091],[42.0,0.0],[130.376,0.0240964],[200.1,0.0]],"turn":6.28319,"width":10.0,"z":[[0.0,0.0],[150.0,0.0],[153.953,0.0035],[157.907,0.0139],[161.86,0.0311],[165.814,0.055],[169.767,0.0855],[173.721,0.1225],[177.674,0.1658],[181.628,0.2153],[185.581,0.271],[189.535,0.3327],[193.488,0.4003],[197.442,0.4736],[201.395,0.5527],[205.349,0.6373],[209.302,0.7273],[213.256,0.8227],[217.209,0.9233],[221.163,1.029],[225.116,1.1397],[229.07,1.2552],[233.023,1.3756],[236.977,1.5006],[240.93,1.6301],[244.884,1.7641],[248.837,1.9023],[252.791,2.0448],[256.744,2.1914],[260.698,2.3419],[264.651,2.4963],[268.605,2.6545],[272.558,2.8163],[276.512,2.9816],[280.465,3.1503],[284.419,3.3223],[288.372,3.4975],[292.326,3.6758],[296.279,3.857],[300.233,4.041],[304.186,4.2278],[308.14,4.4172],[312.093,4.6091],[316.047,4.8034],[320.0,5.0],[323.879,5.1861],[327.757,5.3576],[331.636,5.5162],[335.514,5.6638],[339.393,5.802],[343.271,5.9327],[347.15,6.0574],[351.028,6.1781],[354.907,6.2963],[358.785,6.4139],[362.664,6.5326],[366.542,6.6541],[370.421,6.7802],[374.299,6.9126],[378.178,7.0531],[382.056,7.2033],[385.935,7.3651],[389.813,7.5402],[393.692,7.7302],[397.57,7.937],[401.449,8.1624],[405.327,8.4079],[409.206,8.6754],[413.084,8.9666],[416.963,9.2833],[420.841,9.6272],[424.72,10.0],[428.682,10.4185],[432.644,10.8798],[436.607,11.3816],[440.569,11.9213],[444.532,12.4966],[448.494,13.1049],[452.456,13.7438],[456.419,14.4109],[460.381,15.1038],[464.343,15.8199],[468.306,16.5568],[472.268,17.312],[476.231,18.0832],[480.193,18.8679],[484.155,19.6636],[488.118,20.4679],[492.08,21.2783],[496.042,22.0924],[500.005,22.9076],[503.967,23.7217],[507.93,24.5321],[511.892,25.3364],[515.854,26.1321],[519.817,26.9168],[523.779,27.688],[527.741,28.4432],[531.704,29.1801],[535.666,29.8962],[539.628,30.5891],[543.591,31.2562],[547.553,31.8951],[551.516,32.5034],[555.478,33.0787],[559.44,33.6184],[563.403,34.1202],[567.365,34.5815],[571.327,35.0],[575.198,35.3931],[579.069,35.797],[582.94,36.2102],[586.811,36.6311],[590.682,37.058],[594.553,37.4893],[598.424,37.9235],[602.295,38.3589],[606.166,38.7938],[610.037,39.2268],[613.908,39.6561],[617.779,40.0802],[621.65,40.4974],[625.521,40.9062],[629.392,41.3049],[633.263,41.692],[637.134,42.0657],[641.005,42.4245],[644.876,42.7668],[648.747,43.091],[652.618,43.3955],[656.489,43.6786],[660.36,43.9387],[664.231,44.1743],[668.102,44.3837],[671.973,44.5653],[675.844,44.7175],[679.715,44.8387],[683.585,44.9272],[687.456,44.9815],[691.327,45.0],[695.206,44.9697],[699.084,44.8822],[702.963,44.7428],[706.841,44.5567],[710.72,44.3293],[714.598,44.0657],[718.477,43.7713],[722.355,43.4512],[726.234,43.1109],[730.113,42.7554],[733.991,42.3901],[737.87,42.0203],[741.748,41.6511],[745.627,41.288],[749.505,40.936],[753.384,40.6005],[757.262,40.2867],[761.141,40.0],[765.019,39.7552],[768.898,39.5532],[772.776,39.3781],[776.655,39.2139],[780.533,39.0447],[784.412,38.8547],[788.29,38.6278],[792.169,38.3482],[796.047,38.0],[799.918,37.613],[803.789,37.2269],[807.66,36.8423],[811.531,36.4602],[815.402,36.0813],[819.273,35.7064],[823.144,35.3364],[827.015,34.972],[830.886,34.614],[834.757,34.2633],[838.628,33.9206],[842.499,33.5869],[846.37,33.2627],[850.241,32.9491],[854.112,32.6467],[857.983,32.3564],[861.854,32.079],[865.725,31.8153],[869.596,31.5661],[873.467,31.3322],[877.337,31.1144],[881.208,30.9136],[885.079,30.7304],[888.95,30.5658],[892.821,30.4205],[896.692,30.2954],[900.563,30.1912],[904.434,30.1088],[908.305,30.0489],[912.176,30.0124],[916.047,30.0],[919.988,30.0182],[923.929,30.0719],[927.87,30.1595],[931.811,30.2794],[935.752,30.43],[939.694,30.6097],[943.635,30.8171],[947.576,31.0505],[951.517,31.3084],[955.458,31.5892],[959.399,31.8913],[963.34,32.2132],[967.281,32.5533],[971.222,32.91],[975.163,33.2818],[979.104,33.6671],[983.045,34.0643],[986.986,34.4718],[990.927,34.8882],[994.868,35.3118],[998.81,35.7411],[1002.751,36.1744],[1006.692,36.6103],[1010.633,37.0471],[1014.574,37.4833],[1018.515,37.9173],[1022.456,38.3476],[1026.397,38.7726],[1030.338,39.1907],[1034.279,39.6004],[1038.22,40.0],[1042.149,40.3979],[1046.077,40.8053],[1050.006,41.2217],[1053.935,41.6465],[1057.863,42.079],[1061.792,42.5187],[1065.72,42.9648],[1069.649,43.4169],[1073.577,43.8743],[1077.506,44.3363],[1081.435,44.8024],[1085.363,45.2719],[1089.292,45.7442],[1093.22,46.2188],[1097.149,46.6949],[1101.077,47.172],[1105.006,47.6495],[1108.935,48.1267],[1112.863,48.6031],[1116.792,49.078],[1120.72,49.5508],[1124.649,50.0209],[1128.577,50.4876],[1132.506,50.9504],[1136.435,51.4087],[1140.363,51.8618],[1144.292,52.3091],[1148.22,52.75],[1152.149,53.1839],[1156.077,53.6101],[1160.006,54.0282],[1163.935,54.4373],[1167.863,54.837],[1171.792,55.2266],[1175.72,55.6055],[1179.649,55.973],[1183.577,56.3287],[1187.506,56.6717],[1191.435,57.0017],[1195.363,57.3178],[1199.292,57.6195],[1203.22,57.9062],[1207.149,58.1774],[1211.077,58.4322],[1215.006,58.6702],[1218.935,58.8908],[1222.863,59.0932],[1226.792,59.277],[1230.72,59.4414],[1234.649,59.5859],[1238.577,59.7099],[1242.506,59.8127],[1246.435,59.8937],[1250.363,59.9524],[1254.292,59.988],[1258.22,60.0],[1262.147,59.9689],[1266.074,59.8776],[1270.001,59.7293],[1273.928,59.5273],[1277.855,59.2747],[1281.782,58.9747],[1285.709,58.6305],[1289.636,58.2453],[1293.563,57.8223],[1297.49,57.3647],[1301.417,56.8756],[1305.344,56.3584],[1309.271,55.8161],[1313.198,55.2519],[1317.125,54.6691],[1321.052,54.0708],[1324.979,53.4602],[1328.906,52.8406],[1332.833,52.2151],[1336.76,51.5869],[1340.687,50.9592],[1344.614,50.3351],[1348.541,49.718],[1352.468,49.1109],[1356.395,48.5171],[1360.322,47.9397],[1364.249,47.382],[1368.176,46.8472],[1372.103,46.3383],[1376.03,45.8587],[1379.957,45.4116],[1383.884,45.0],[1387.831,44.6002],[1391.779,44.1908],[1395.726,43.7727],[1399.673,43.3467],[1403.621,42.9136],[1407.568,42.4741],[1411.516,42.0292],[1415.463,41.5797],[1419.41,41.1263],[1423.358,40.6699],[1427.305,40.2114],[1431.252,39.7514],[1435.2,39.2909],[1439.147,38.8307],[1443.094,38.3716],[1447.042,37.9144],[1450.989,37.46],[1454.937,37.009],[1458.884,36.5625],[1462.831,36.1212],[1466.779,35.6858],[1470.726,35.2573],[1474.673,34.8365],[1478.621,34.4241],[1482.568,34.021],[1486.516,33.6281],[1490.463,33.2461],[1494.41,32.8758],[1498.358,32.5181],[1502.305,32.1738],[1506.252,31.8437],[1510.2,31.5286],[1514.147,31.2295],[1518.094,30.9469],[1522.042,30.6819],[1525.989,30.4352],[1529.937,30.2076],[1533.884,30.0],[1537.811,29.7865],[1541.738,29.5419],[1545.665,29.2707],[1549.592,28.9773],[1553.519,28.6665],[1557.446,28.3427],[1561.373,28.0105],[1565.3,27.6745],[1569.227,27.3392],[1573.154,27.0091],[1577.081,26.6889],[1581.008,26.383],[1584.935,26.0961],[1588.862,25.8326],[1592.789,25.5972],[1596.716,25.3943],[1600.643,25.2286],[1604.57,25.1047],[1608.497,25.0269],[1612.424,25.0],[1616.295,25.0032],[1620.166,25.013],[1624.037,25.0299],[1627.908,25.0542],[1631.779,25.0864],[1635.65,25.1269],[1639.521,25.176],[1643.391,25.2342],[1647.262,25.3018],[1651.133,25.3793],[1655.004,25.4671],[1658.875,25.5655],[1662.746,25.6751],[1666.617,25.7961],[1670.488,25.929],[1674.359,26.0741],[1678.23,26.232],[1682.101,26.403],[1685.972,26.5874],[1689.843,26.7858],[1693.714,26.9984],[1697.585,27.2258],[1701.456,27.4682],[1705.327,27.7262],[1709.198,28.0001],[1713.069,28.2903],[1716.94,28.5972],[1720.811,28.9212],[1724.682,29.2627],[1728.553,29.6222],[1732.424,30.0],[1736.351,30.3907],[1740.278,30.7762],[1744.205,31.1549],[1748.132,31.5253],[1752.059,31.8857],[1755.986,32.2345],[1759.913,32.5702],[1763.84,32.891],[1767.767,33.1954],[1771.694,33.4817],[1775.621,33.7485],[1779.548,33.994],[1783.475,34.2166],[1787.402,34.4148],[1791.329,34.5869],[1795.256,34.7313],[1799.183,34.8465],[1803.11,34.9307],[1807.037,34.9824],[1810.964,35.0],[1875.964,35.0],[1879.852,35.0302],[1883.741,35.118],[1887.63,35.2593],[1891.519,35.4499],[1895.408,35.6859],[1899.297,35.963],[1903.186,36.2771],[1907.075,36.6241],[1910.964,37.0],[1914.704,37.3706],[1918.444,37.7349],[1922.184,38.0941],[1925.924,38.4492],[1929.664,38.8012],[1933.404,39.1511],[1940.883,39.8489],[1944.623,40.1988],[1948.363,40.5508],[1952.103,40.9059],[1955.843,41.2651],[1959.583,41.6294],[1963.323,42.0],[1967.212,42.3647],[1971.101,42.6831],[1974.99,42.9583],[1978.879,43.1934],[1982.768,43.3915],[1986.657,43.5556],[1990.546,43.6888],[1994.435,43.7942],[1998.323,43.875],[2002.212,43.9342],[2006.101,43.9748],[2009.99,44.0],[2013.879,44.0129],[2017.768,44.0165],[2021.657,44.0139],[2029.435,44.0026],[2033.323,44.0],[2037.25,43.9781],[2041.177,43.914],[2045.104,43.8103],[2049.031,43.6695],[2052.958,43.4941],[2056.885,43.2866],[2060.812,43.0495],[2064.739,42.7854],[2068.666,42.4967],[2072.593,42.186],[2076.52,41.8558],[2080.447,41.5086],[2084.374,41.1469],[2088.301,40.7732],[2092.228,40.3901],[2096.155,40.0],[2100.034,39.6002],[2103.912,39.1785],[2107.791,38.7377],[2111.669,38.2808],[2115.548,37.8107],[2119.426,37.3302],[2123.305,36.8424],[2127.183,36.35],[2131.062,35.856],[2134.94,35.3633],[2138.819,34.8748],[2142.697,34.3934],[2146.576,33.922],[2150.454,33.4636],[2154.333,33.0209],[2158.211,32.597],[2162.09,32.1947],[2165.968,31.8169],[2169.847,31.4665],[2173.725,31.1465],[2177.604,30.8598],[2181.482,30.6092],[2185.361,30.3976],[2189.24,30.228],[2193.118,30.1033],[2196.997,30.0263],[2200.875,30.0],[2204.831,30.0108],[2208.787,30.0428],[2212.743,30.0957],[2216.699,30.1688],[2220.655,30.2618],[2224.611,30.3741],[2228.567,30.5052],[2232.523,30.6548],[2236.479,30.8223],[2240.435,31.0072],[2244.392,31.2091],[2248.348,31.4274],[2252.304,31.6618],[2256.26,31.9117],[2260.216,32.1766],[2264.172,32.4561],[2268.128,32.7497],[2272.084,33.057],[2276.04,33.3773],[2279.996,33.7103],[2283.952,34.0555],[2287.908,34.4124],[2291.864,34.7806],[2295.82,35.1594],[2299.776,35.5486],[2303.732,35.9475],[2307.688,36.3558],[2311.644,36.7729],[2315.6,37.1983],[2319.556,37.6317],[2323.512,38.0724],[2327.468,38.5201],[2331.424,38.9742],[2335.381,39.4343],[2339.337,39.8999],[2343.293,40.3705],[2347.249,40.8456],[2351.205,41.3248],[2355.161,41.8076],[2359.117,42.2935],[2363.073,42.782],[2367.029,43.2726],[2370.985,43.765],[2374.941,44.2585],[2378.897,44.7528],[2382.853,45.2472],[2386.809,45.7415],[2390.765,46.235],[2394.721,46.7274],[2398.677,47.218],[2402.633,47.7065],[2406.589,48.1924],[2410.545,48.6752],[2414.501,49.1544],[2418.457,49.6295],[2422.414,50.1001],[2426.37,50.5657],[2430.326,51.0258],[2434.282,51.4799],[2438.238,51.9276],[2442.194,52.3683],[2446.15,52.8017],[2450.106,53.2271],[2454.062,53.6442],[2458.018,54.0525],[2461.974,54.4514],[2465.93,54.8406],[2469.886,55.2194],[2473.842,55.5876],[2477.798,55.9445],[2481.754,56.2897],[2485.71,56.6227],[2489.666,56.943],[2493.622,57.2503],[2497.578,57.5439],[2501.534,57.8234],[2505.49,58.0883],[2509.446,58.3382],[2513.403,58.5726],[2517.359,58.7909],[2521.315,58.9928],[2525.271,59.1777],[2529.227,59.3452],[2533.183,59.4948],[2537.139,59.6259],[2541.095,59.7382],[2545.051,59.8312],[2549.007,59.9043],[2552.963,59.9572],[2556.919,59.9892],[2560.875,60.0],[2692.291,60.0],[2696.109,59.9662],[2699.927,59.8687],[2703.745,59.7131],[2707.563,59.5051],[2711.381,59.2505],[2715.198,58.9549],[2719.016,58.624],[2722.834,58.2636],[2726.652,57.8793],[2730.47,57.4769],[2734.288,57.0619],[2738.106,56.6403],[2741.924,56.2176],[2745.742,55.7995],[2749.56,55.3917],[2753.377,55.0],[2757.24,54.6134],[2761.102,54.2255],[2764.964,53.8353],[2768.826,53.4419],[2772.688,53.0446],[2776.55,52.6423],[2780.412,52.2343],[2784.274,51.8195],[2788.136,51.3973],[2791.998,50.9665],[2795.86,50.5265],[2799.722,50.0762],[2803.584,49.6148],[2807.446,49.1415],[2811.309,48.6552],[2815.171,48.1552],[2819.033,47.6406],[2822.895,47.1104],[2826.757,46.5638],[2830.619,45.9999],[2834.481,45.4178],[2838.343,44.8166],[2842.205,44.1955],[2846.067,43.5535],[2849.929,42.8898],[2853.791,42.2035],[2857.653,41.4937],[2861.515,40.7595],[2865.377,40.0],[2869.344,39.2236],[2873.311,38.4767],[2877.277,37.7527],[2881.244,37.0451],[2885.211,36.3473],[2889.177,35.6527],[2893.144,34.9549],[2897.111,34.2473],[2901.077,33.5233],[2905.044,32.7764],[2909.011,32.0],[2912.588,31.2476],[2916.166,30.4364],[2919.744,29.5889],[2923.322,28.7276],[2926.9,27.8749],[2930.477,27.0533],[2934.055,26.2853],[2937.633,25.5934],[2941.211,25.0],[2945.089,24.4072],[2948.968,23.7992],[2952.846,23.1866],[2956.725,22.5798],[2960.603,21.9893],[2964.482,21.4256],[2968.36,20.8991],[2972.239,20.4205],[2976.117,20.0],[2980.074,19.5994],[2984.03,19.1895],[2987.987,18.7711],[2991.943,18.3452],[2995.9,17.9126],[2999.856,17.4743],[3003.813,17.0311],[3007.769,16.5839],[3011.726,16.1336],[3015.683,15.681],[3019.639,15.2272],[3023.596,14.7728],[3027.552,14.319],[3031.509,13.8664],[3035.465,13.4161],[3039.422,12.9689],[3043.378,12.5257],[3047.335,12.0874],[3051.291,11.6548],[3055.248,11.2289],[3059.204,10.8105],[3063.161,10.4006],[3067.117,10.0],[3071.107,9.621],[3075.096,9.2802],[3079.085,8.9752],[3083.075,8.7038],[3087.064,8.4633],[3091.053,8.2515],[3095.043,8.066],[3099.032,7.9044],[3103.021,7.7642],[3107.011,7.6431],[3111.0,7.5388],[3114.989,7.4487],[3118.979,7.3705],[3122.968,7.3019],[3126.957,7.2403],[3130.946,7.1836],[3134.936,7.1291],[3138.925,7.0746],[3142.914,7.0176],[3146.904,6.9558],[3150.893,6.8868],[3154.882,6.8081],[3158.872,6.7175],[3162.861,6.6124],[3166.85,6.4905],[3170.84,6.3494],[3174.829,6.1867],[3178.818,6.0],[3182.626,5.8176],[3186.434,5.6495],[3190.241,5.4931],[3194.049,5.3457],[3197.857,5.2048],[3201.665,5.0678],[3205.472,4.9322],[3209.28,4.7952],[3213.088,4.6543],[3216.895,4.5069],[3220.703,4.3505],[3224.511,4.1824],[3228.318,4.0],[3232.245,3.8064],[3236.172,3.6181],[3240.099,3.4353],[3244.026,3.2577],[3247.953,3.0855],[3251.88,2.9184],[3255.807,2.7566],[3259.734,2.5999],[3263.661,2.4482],[3267.588,2.3017],[3271.515,2.1601],[3275.442,2.0235],[3279.369,1.8918],[3283.296,1.7649],[3287.223,1.6429],[3291.15,1.5257],[3295.077,1.4132],[3299.004,1.3054],[3302.931,1.2022],[3306.858,1.1036],[3310.785,1.0096],[3314.712,0.9201],[3318.639,0.835],[3322.566,0.7544],[3326.493,0.6781],[3330.42,0.6062],[3334.347,0.5385],[3338.274,0.4751],[3342.201,0.4159],[3346.128,0.3608],[3350.055,0.3099],[3353.982,0.2629],[3357.909,0.22],[3361.836,0.1811],[3365.763,0.1461],[3369.69,0.1149],[3373.617,0.0876],[3377.544,0.0641],[3381.471,0.0443],[3385.398,0.0283],[3389.325,0.0158],[3393.252,0.007],[3397.179,0.0017],[3401.106,0.0],[3773.582,0.0]]},
"road/brondehach": {"copyright":"(C) 2005 by Charalampos Alexopoulos","len":3919.321,"segs":[[86.0,0.0],[3.733,-0.00326797],[3.733,-0.00311457],[3.733,-0.00297493],[3.733,-0.00284726],[3.733,-0.00273011],[3.733,-0.00262221],[3.733,-0.00252252],[3.733,-0.00243013],[3.733,-0.00234427],[3.733,-0.00226427],[3.733,-0.00218955],[3.733,-0.00211961],[3.733,-0.00205399],[3.733,-0.00199232],[3.733,-0.00193424],[3.293,-0.00403226],[3.293,-0.00445104],[3.293,-0.00496689],[3.293,-0.00561798],[3.293,-0.00646552],[3.293,-0.00761421],[3.293,-0.00925926],[23.0,0.0],[3.809,-0.00680272],[3.809,-0.00682261],[3.809,-0.00684262],[3.809,-0.00686275],[3.809,-0.00688299],[3.809,-0.00690335],[3.809,-0.00692384],[3.809,-0.00694444],[3.822,-0.00900901],[3.822,-0.0090312],[3.822,-0.0090535],[3.822,-0.00907591],[3.822,-0.00909843],[3.822,-0.00912106],[3.822,-0.00914381],[3.822,-0.00916667],[3.822,-0.00918964],[3.822,-0.00921273],[3.822,-0.00923594],[3.822,-0.00925926],[3.719,-0.025],[3.719,-0.0221239],[3.719,-0.0198413],[3.719,-0.0179856],[3.719,-0.0164474],[3.719,-0.0151515],[3.719,-0.0140449],[3.719,-0.013089],[3.719,-0.0122549],[3.719,-0.0115207],[3.719,-0.0108696],[3.481,-0.0045045],[3.481,-0.00465477],[3.481,-0.00481541],[3.481,-0.00498753],[3.481,-0.00517241],[3.481,-0.00537153],[3.481,-0.00558659],[3.67,-0.00502513],[3.67,-0.00548589],[3.67,-0.00603969],[3.67,-0.00671785],[3.67,-0.00756757],[3.67,-0.00866337],[3.67,-0.0101302],[3.67,-0.0121951],[76.0,0.0],[3.354,-0.00746269],[3.354,-0.00660793],[3.354,-0.00592885],[3.354,-0.00537634],[3.354,-0.00491803],[3.354,-0.00453172],[3.354,-0.00420168],[100.0,0.0],[3.416,-0.0178571],[3.416,-0.019544],[3.416,-0.0215827],[3.416,-0.0240964],[3.416,-0.0272727],[3.416,-0.0314136],[3.416,-0.037037],[55.494,-0.030303],[3.658,-0.0291971],[3.658,-0.028169],[3.658,-0.0272109],[3.658,-0.0263158],[3.658,-0.0254777],[3.658,-0.0246914],[3.658,-0.0239521],[3.658,-0.0232558],[95.0,0.0],[3.488,0.00952381],[3.488,0.0100251],[3.488,0.010582],[3.488,0.0112045],[3.488,0.0119048],[3.488,0.0126984],[3.488,0.0136054],[3.488,0.014652],[3.488,0.015873],[49.0,0.0],[3.493,0.0217391],[3.493,0.0222222],[3.493,0.0227273],[3.493,0.0232558],[3.569,0.037037],[3.569,0.0351562],[3.569,0.0334572],[3.569,0.0319149],[3.569,0.0305085],[3.569,0.0292208],[3.569,0.0280374],[3.569,0.0269461],[3.569,0.0259366],[3.569,0.025],[94.0,0.0],[3.707,0.00310559],[3.707,0.0031927],[3.707,0.00328484],[3.707,0.00338246],[3.707,0.00348606],[3.707,0.0035962],[3.707,0.00371353],[3.707,0.00383877],[3.707,0.00397276],[3.707,0.00411644],[3.707,0.0042709],[3.707,0.0044374],[3.707,0.00461741],[3.707,0.00481265],[3.707,0.00502513],[73.0,0.0],[2.728,0.00242131],[2.728,0.00249522],[2.728,0.00257378],[2.728,0.00265745],[2.728,0.00274675],[2.728,0.00284225],[2.728,0.00294464],[2.728,0.00305468],[2.728,0.00317326],[2.728,0.00330142],[2.728,0.00344037],[2.728,0.00359152],[2.728,0.00375657],[2.728,0.00393752],[2.728,0.00413679],[2.728,0.0043573],[2.728,0.00460264],[2.728,0.00487726],[2.728,0.00518672],[2.728,0.00553812],[2.728,0.00594059],[2.728,0.00640615],[2.728,0.00695088],[2.728,0.00759686],[2.728,0.00837521],[2.728,0.00933126],[2.728,0.0105337],[2.728,0.0120919],[2.728,0.0141911],[2.728,0.0171723],[2.728,0.0217391],[3.578,0.00729927],[3.578,0.0078125],[3.578,0.00840336],[3.578,0.00909091],[3.578,0.00990099],[3.578,0.0108696],[3.578,0.0120482],[3.578,0.0135135],[3.578,0.0153846],[3.578,0.0178571],[3.804,0.0188679],[3.804,0.01875],[3.804,0.0186335],[3.804,0.0185185],[3.804,0.0184049],[3.804,0.0182927],[3.804,0.0181818],[3.804,0.0180723],[3.804,0.0179641],[3.804,0.0178571],[3.947,0.0178571],[3.947,0.0180505],[3.947,0.0182482],[3.947,0.0184502],[3.947,0.0186567],[3.947,0.0188679],[3.947,0.019084],[3.947,0.019305],[3.947,0.0195313],[3.947,0.0197628],[3.947,0.02],[176.0,0.0],[3.667,-0.0049505],[3.667,-0.00497288],[3.667,-0.00499546],[3.667,-0.00501825],[3.667,-0.00504125],[3.667,-0.00506446],[3.667,-0.00508788],[3.667,-0.00511152],[3.667,-0.00513539],[3.667,-0.00515947],[3.667,-0.00518379],[3.667,-0.00520833],[417.0,0.0],[3.76,-0.0060241],[3.76,-0.00613706],[3.76,-0.00625434],[3.76,-0.0063762],[3.76,-0.00650289],[3.76,-0.00663472],[3.76,-0.00677201],[3.76,-0.0069151],[3.76,-0.00706436],[3.76,-0.00722022],[3.76,-0.0073831],[3.76,-0.0075535],[3.76,-0.00773196],[3.76,-0.00791905],[3.76,-0.00811542],[3.76,-0.00832178],[3.76,-0.0085389],[3.76,-0.00876766],[3.76,-0.00900901],[3.677,-0.00952381],[3.677,-0.00972447],[3.677,-0.00993377],[3.677,-0.0101523],[3.677,-0.0103806],[3.677,-0.0106195],[3.677,-0.0108696],[3.677,-0.0111317],[3.677,-0.0114068],[3.677,-0.0116959],[3.677,-0.012],[3.677,-0.0123203],[3.677,-0.0126582],[3.939,-0.00746269],[3.939,-0.00768156],[3.939,-0.00791367],[3.939,-0.00816024],[3.939,-0.00842266],[3.939,-0.00870253],[3.939,-0.00900164],[3.939,-0.00932203],[3.939,-0.00966608],[3.939,-0.0100365],[3.939,-0.0104364],[3.939,-0.0108696],[152.0,0.0],[3.774,-0.0012987],[3.774,-0.00130208],[3.774,-0.00130548],[3.774,-0.0013089],[3.774,-0.00131234],[3.774,-0.00131579],[3.774,-0.00131926],[3.774,-0.00132275],[3.774,-0.00132626],[3.774,-0.00132979],[3.774,-0.00133333],[3.774,-0.0013369],[3.774,-0.00134048],[3.774,-0.00134409],[3.266,-0.00952381],[3.266,-0.0105708],[3.266,-0.0118765],[3.266,-0.0135501],[3.266,-0.0157729],[3.266,-0.0188679],[3.749,-0.027027],[3.749,-0.0241935],[3.749,-0.0218978],[3.749,-0.02],[3.741,-0.0232558],[3.741,-0.0273973],[3.741,-0.0333333],[79.0,0.0],[3.503,-0.0105263],[3.503,-0.0112923],[3.503,-0.0121786],[3.503,-0.0132159],[3.503,-0.0144462],[3.503,-0.0159292],[3.503,-0.0177515],[3.503,-0.0200445],[3.503,-0.0230179],[3.503,-0.027027],[112.0,0.0],[3.957,-0.00653595],[3.957,-0.00661959],[3.957,-0.00670541],[3.957,-0.00679348],[3.957,-0.00688389],[3.957,-0.00697674],[3.957,-0.00707214],[3.957,-0.00717017],[3.957,-0.00727096],[3.957,-0.00737463],[3.957,-0.0074813],[3.957,-0.00759109],[3.957,-0.00770416],[3.957,-0.00782065],[3.957,-0.00794071],[3.957,-0.00806452],[81.0,0.0],[18.5,-0.05],[3.709,0.0151515],[3.709,0.0171429],[3.709,0.0197368],[3.709,0.0232558],[3.625,0.027027],[3.625,0.05],[19.0,0.0],[3.902,-0.015873],[3.902,-0.0153531],[3.902,-0.0148662],[3.902,-0.0144092],[3.902,-0.0139795],[3.902,-0.0135747],[3.902,-0.0131926],[3.902,-0.0128315],[3.902,-0.0124896],[3.902,-0.0121655],[3.902,-0.0118577],[3.902,-0.0115652],[3.902,-0.0112867],[3.902,-0.0110213],[3.902,-0.0107681],[3.902,-0.0105263],[93.0,0.0],[3.55,0.0121951],[3.55,0.0129032],[3.55,0.0136986],[3.55,0.0145985],[3.55,0.015625],[3.55,0.0168067],[3.55,0.0181818],[3.55,0.019802],[3.55,0.0217391],[3.55,0.0240964],[3.55,0.027027],[3.761,0.0232558],[3.761,0.023622],[3.761,0.024],[3.761,0.0243902],[3.761,0.0247934],[3.761,0.0252101],[3.761,0.025641],[3.761,0.026087],[3.761,0.0265487],[3.761,0.027027],[383.0,0.0],[3.936,-0.02],[3.936,-0.0188172],[3.936,-0.0177665],[3.936,-0.0168269],[3.936,-0.0159817],[3.936,-0.0152174],[3.936,-0.0145228],[3.936,-0.0138889],[3.568,-0.0188679],[3.568,-0.0152672],[3.568,-0.0128205],[3.568,-0.0110497],[3.568,-0.00970874],[3.568,-0.00865801],[3.568,-0.0078125],[3.568,-0.00711744],[3.568,-0.00653595],[3.665,-0.0116009],[3.665,-0.0110213],[3.665,-0.0104969],[3.665,-0.01002],[3.665,-0.00958466],[3.665,-0.00918555],[3.665,-0.00881834],[3.665,-0.00847937],[3.665,-0.00816549],[3.665,-0.00787402],[3.576,-0.00787402],[3.576,-0.00721402],[3.576,-0.0066561],[3.576,-0.00617829],[3.576,-0.00576448],[3.576,-0.00540262],[3.576,-0.00508351],[3.576,-0.0048],[3.576,-0.00454644],[3.576,-0.00431832],[3.576,-0.004112],[3.576,-0.0039245],[3.576,-0.00375335],[3.576,-0.00359651],[3.576,-0.00345224],[3.576,-0.00331911],[3.576,-0.00319586],[3.576,-0.00308144],[3.576,-0.00297493],[3.576,-0.00287553],[3.576,-0.00278256],[3.576,-0.00269542],[3.903,-0.00403226],[3.903,-0.00403877],[3.903,-0.00404531],[3.903,-0.00405186],[3.903,-0.00405844],[3.903,-0.00406504],[3.903,-0.00407166],[3.903,-0.0040783],[3.903,-0.00408497],[3.903,-0.00409165],[3.903,-0.00409836],[3.915,-0.0070373],[3.915,-0.00696803],[3.915,-0.00690012],[3.915,-0.00683352],[3.915,-0.00676819],[3.915,-0.0067041],[3.915,-0.00664121],[3.915,-0.00657949],[3.915,-0.0065189],[3.915,-0.00645943],[3.915,-0.00640102],[3.915,-0.00634367],[3.915,-0.00628733],[3.915,-0.00623199],[3.915,-0.00617761],[3.915,-0.00612417],[3.915,-0.00607165],[3.915,-0.00602002],[3.915,-0.00596926],[3.915,-0.00591935],[3.915,-0.00587027],[3.915,-0.00582199],[3.915,-0.00577451],[3.915,-0.00572779],[3.915,-0.00568182],[183.8,0.0]],"turn":-6.28319,"width":13.0,"z":[[0.0,0.0],[2.0,0.0],[5.818,0.0034],[9.636,0.0133],[13.455,0.0291],[17.273,0.0505],[21.091,0.0769],[24.909,0.1079],[28.727,0.143],[32.545,0.1818],[36.364,0.2236],[40.182,0.2682],[44.0,0.315],[47.818,0.3635],[51.636,0.4133],[55.455,0.4639],[59.273,0.5147],[63.091,0.5655],[66.909,0.6156],[70.727,0.6646],[74.545,0.712],[78.364,0.7573],[82.182,0.8002],[86.0,0.84],[89.733,0.8813],[93.465,0.928],[97.198,0.9797],[100.93,1.0357],[104.663,1.0954],[108.395,1.1581],[112.128,1.2232],[115.86,1.2903],[119.593,1.3585],[127.058,1.4962],[130.79,1.5644],[134.523,1.6314],[138.255,1.6966],[141.988,1.7593],[145.28,1.7963],[148.573,1.7999],[151.866,1.7791],[155.158,1.7431],[158.451,1.701],[161.743,1.6619],[165.036,1.635],[168.869,1.61],[172.702,1.5754],[176.536,1.5344],[184.202,1.446],[188.036,1.405],[191.845,1.358],[195.654,1.2955],[199.463,1.2211],[203.272,1.1384],[207.081,1.0509],[210.89,0.9622],[214.699,0.8759],[218.508,0.7956],[222.33,0.7161],[226.152,0.631],[229.974,0.5411],[233.796,0.4473],[237.618,0.3503],[241.44,0.2509],[245.262,0.1499],[252.906,-0.0537],[256.728,-0.1547],[260.55,-0.2541],[264.372,-0.3511],[268.091,-0.461],[271.81,-0.5896],[275.529,-0.7339],[279.248,-0.8911],[282.967,-1.0582],[286.686,-1.2322],[290.405,-1.4101],[294.124,-1.589],[297.844,-1.7659],[301.563,-1.9379],[305.282,-2.102],[308.763,-2.2559],[312.245,-2.4334],[315.726,-2.628],[319.207,-2.8333],[322.689,-3.0429],[326.17,-3.2504],[329.652,-3.4493],[333.322,-3.6825],[336.992,-3.9399],[340.662,-4.2161],[344.331,-4.5053],[348.001,-4.8019],[351.671,-5.1005],[355.341,-5.3953],[359.011,-5.6808],[362.857,-5.9327],[366.704,-6.1519],[370.55,-6.341],[374.396,-6.5028],[378.242,-6.64],[382.088,-6.7554],[385.934,-6.8517],[389.78,-6.9316],[393.627,-6.9978],[397.473,-7.0531],[401.319,-7.1002],[405.165,-7.1419],[409.011,-7.1808],[412.725,-7.1884],[416.44,-7.1459],[420.154,-7.0671],[423.868,-6.9655],[427.583,-6.8548],[431.297,-6.7487],[435.011,-6.6608],[438.365,-6.5635],[441.719,-6.4194],[445.073,-6.2413],[448.427,-6.0418],[451.782,-5.8338],[455.136,-5.6301],[458.49,-5.4434],[461.74,-5.2383],[464.99,-4.9722],[468.24,-4.6817],[471.49,-4.4034],[508.49,-1.4434],[512.336,-1.1471],[516.182,-0.8717],[520.028,-0.6146],[523.874,-0.3729],[527.72,-0.1439],[531.567,0.075],[535.413,0.2867],[539.259,0.4938],[543.105,0.699],[546.951,0.9052],[550.797,1.1151],[554.643,1.3313],[558.49,1.5566],[561.906,1.7547],[565.322,1.9202],[568.739,2.0621],[572.155,2.1892],[575.572,2.3105],[578.988,2.4346],[582.404,2.5706],[586.244,2.7007],[590.084,2.7925],[593.924,2.8586],[601.603,2.9653],[605.443,3.0314],[609.043,3.0528],[612.642,2.9864],[616.242,2.8525],[619.842,2.6714],[623.441,2.4633],[627.041,2.2484],[630.641,2.0471],[634.241,1.8795],[637.899,1.6934],[641.556,1.4391],[645.214,1.1303],[648.872,0.7805],[652.53,0.4034],[659.846,-0.3781],[663.504,-0.7552],[667.161,-1.105],[762.161,-9.655],[765.65,-9.94],[769.138,-10.1585],[772.627,-10.324],[776.115,-10.4497],[779.604,-10.5488],[786.581,-10.7204],[790.069,-10.8195],[793.558,-10.9452],[797.327,-11.0792],[801.096,-11.1825],[804.865,-11.259],[808.635,-11.3127],[812.404,-11.3478],[816.173,-11.3681],[819.942,-11.3777],[823.711,-11.3806],[827.481,-11.3808],[831.25,-11.3823],[835.019,-11.3892],[838.788,-11.4055],[842.558,-11.4352],[846.05,-11.4549],[849.543,-11.4527],[853.036,-11.4417],[856.529,-11.4352],[860.098,-11.4283],[863.666,-11.4091],[867.235,-11.3797],[870.804,-11.3424],[874.373,-11.2993],[877.942,-11.2525],[881.51,-11.2043],[885.079,-11.1568],[888.648,-11.1122],[892.217,-11.0727],[895.55,-11.0208],[902.217,-10.8727],[986.217,-9.1927],[989.924,-9.112],[993.631,-9.0223],[997.338,-8.9244],[1001.045,-8.8195],[1004.752,-8.7086],[1008.458,-8.5925],[1012.165,-8.4725],[1015.872,-8.3494],[1019.579,-8.2243],[1026.993,-7.972],[1030.7,-7.8469],[1034.407,-7.7238],[1038.114,-7.6037],[1041.821,-7.4877],[1091.821,-5.9877],[1095.655,-5.8786],[1099.488,-5.779],[1103.321,-5.6858],[1110.988,-5.5059],[1114.821,-5.4127],[1199.376,-2.4086],[1235.16,-1.4401],[1238.964,-1.3414],[1242.768,-1.2362],[1246.571,-1.1257],[1250.375,-1.0109],[1254.178,-0.8932],[1257.982,-0.7735],[1261.786,-0.6531],[1265.589,-0.5331],[1269.393,-0.4145],[1273.197,-0.2987],[1277.144,-0.1664],[1281.091,-0.0093],[1285.039,0.1687],[1288.986,0.3637],[1292.933,0.5718],[1296.881,0.789],[1300.828,1.0115],[1304.775,1.2352],[1308.722,1.4564],[1312.67,1.671],[1316.617,1.8751],[1320.463,2.0788],[1324.309,2.3034],[1328.156,2.5463],[1332.002,2.8046],[1335.848,3.0756],[1339.694,3.3567],[1343.54,3.645],[1347.386,3.9379],[1351.232,4.2327],[1355.079,4.5265],[1358.925,4.8166],[1362.771,5.1004],[1366.617,5.3751],[1370.474,5.6343],[1374.331,5.8724],[1378.189,6.0907],[1382.046,6.29],[1385.903,6.4715],[1389.76,6.6362],[1393.617,6.7851],[1397.474,6.9194],[1401.331,7.04],[1405.189,7.148],[1409.046,7.2445],[1412.903,7.3305],[1416.76,7.407],[1420.617,7.4751],[1424.474,7.5359],[1428.331,7.5904],[1432.189,7.6396],[1436.046,7.6847],[1439.903,7.7266],[1443.76,7.7664],[1447.617,7.8051],[1451.367,7.8366],[1455.117,7.8572],[1458.867,7.8684],[1462.617,7.8718],[1466.367,7.8689],[1470.117,7.8614],[1473.867,7.8507],[1481.367,7.8262],[1485.117,7.8155],[1488.867,7.808],[1492.617,7.8051],[1496.284,7.7993],[1499.95,7.7827],[1503.617,7.757],[1507.283,7.7236],[1510.95,7.6841],[1514.617,7.6401],[1518.283,7.593],[1525.616,7.4957],[1529.283,7.4486],[1532.95,7.4045],[1536.616,7.365],[1540.462,7.3209],[1544.308,7.2662],[1548.155,7.2025],[1552.001,7.1311],[1555.847,7.0532],[1559.693,6.9704],[1563.539,6.8839],[1567.385,6.7952],[1571.232,6.7055],[1575.078,6.6163],[1578.924,6.5289],[1582.77,6.4447],[1586.616,6.365],[1590.573,6.2758],[1594.529,6.1673],[1598.486,6.0408],[1602.442,5.8977],[1606.399,5.7394],[1610.355,5.5671],[1614.312,5.3823],[1618.268,5.1863],[1622.225,4.9804],[1626.181,4.766],[1630.138,4.5443],[1634.094,4.3169],[1638.051,4.085],[1642.007,3.8499],[1645.964,3.613],[1649.92,3.3757],[1653.877,3.1393],[1657.834,2.9051],[1661.79,2.6745],[1665.747,2.4489],[1669.703,2.2295],[1673.66,2.0178],[1677.616,1.815],[1681.216,1.6419],[1684.816,1.4809],[1688.416,1.3301],[1692.016,1.1872],[1695.616,1.05],[1699.216,0.9165],[1702.816,0.7843],[1706.416,0.6515],[1710.016,0.5158],[1713.616,0.375],[1717.172,0.2701],[1720.727,0.231],[1724.283,0.2446],[1727.838,0.2978],[1731.394,0.3772],[1738.505,0.5625],[1742.061,0.6419],[1745.616,0.695],[1749.564,0.7466],[1753.511,0.8212],[1757.458,0.9168],[1761.406,1.0314],[1765.353,1.163],[1769.3,1.3098],[1773.248,1.4696],[1777.195,1.6406],[1781.142,1.8208],[1785.09,2.0083],[1789.037,2.2009],[1792.985,2.3969],[1796.932,2.5941],[1800.879,2.7907],[1804.827,2.9847],[1808.774,3.1741],[1812.721,3.3569],[1816.669,3.5312],[1820.616,3.695],[1824.44,3.8654],[1828.263,4.0686],[1832.087,4.3015],[1835.91,4.5608],[1839.734,4.8434],[1843.557,5.1461],[1847.381,5.4657],[1851.204,5.7991],[1855.028,6.1431],[1858.851,6.4945],[1862.675,6.8502],[1866.498,7.2068],[1870.322,7.5614],[1874.146,7.9107],[1877.969,8.2515],[1881.793,8.5807],[1885.616,8.895],[1889.394,9.1932],[1893.172,9.4836],[1896.949,9.7671],[1900.727,10.0442],[1904.505,10.3158],[1908.283,10.5824],[1912.061,10.8449],[1915.838,11.1039],[1919.616,11.36],[1923.394,11.6141],[1927.172,11.8668],[1934.727,12.3707],[1938.505,12.6234],[1942.283,12.8774],[1946.061,13.1336],[1949.838,13.3926],[1953.616,13.655],[1957.377,13.9105],[1961.137,14.1437],[1964.897,14.3566],[1968.658,14.5512],[1972.418,14.7292],[1976.178,14.8927],[1979.939,15.0434],[1983.699,15.1834],[1987.459,15.3145],[1991.22,15.4386],[1994.98,15.5577],[1998.741,15.6736],[2002.501,15.7882],[2006.261,15.9034],[2010.022,16.0212],[2013.782,16.1434],[2017.542,16.272],[2021.303,16.4088],[2025.063,16.5558],[2028.74,16.693],[2032.416,16.8101],[2036.093,16.9096],[2039.769,16.9943],[2043.446,17.0666],[2047.122,17.1293],[2050.799,17.185],[2054.475,17.2363],[2058.152,17.2859],[2061.828,17.3363],[2065.505,17.3903],[2069.181,17.4503],[2072.858,17.5192],[2076.797,17.5863],[2080.736,17.6301],[2084.674,17.654],[2088.613,17.6612],[2092.552,17.6551],[2096.491,17.639],[2100.43,17.6162],[2108.307,17.5641],[2112.246,17.5414],[2116.185,17.5253],[2120.124,17.5192],[2123.942,17.5059],[2127.76,17.4687],[2131.578,17.4113],[2135.396,17.3374],[2139.215,17.251],[2143.033,17.1557],[2146.851,17.0553],[2150.669,16.9537],[2154.487,16.8546],[2158.306,16.7619],[2162.124,16.6792],[2166.052,16.6061],[2169.981,16.5437],[2173.909,16.4913],[2177.838,16.4483],[2181.767,16.4141],[2185.695,16.3881],[2189.624,16.3698],[2193.552,16.3585],[2197.481,16.3536],[2201.409,16.3545],[2205.338,16.3606],[2209.267,16.3713],[2213.195,16.386],[2217.124,16.4042],[2221.052,16.4251],[2224.981,16.4483],[2228.909,16.473],[2232.838,16.4988],[2236.767,16.5249],[2240.695,16.5509],[2244.624,16.5761],[2248.552,16.5998],[2252.481,16.6216],[2256.409,16.6407],[2260.338,16.6566],[2264.267,16.6688],[2268.195,16.6765],[2272.124,16.6792],[2275.898,16.687],[2279.673,16.7092],[2283.447,16.7442],[2287.222,16.7901],[2290.996,16.8453],[2294.771,16.908],[2298.545,16.9765],[2302.319,17.049],[2306.094,17.1238],[2309.868,17.1992],[2313.643,17.2734],[2317.417,17.3448],[2321.192,17.4115],[2324.966,17.4719],[2328.232,17.5183],[2331.498,17.5562],[2334.764,17.5882],[2341.296,17.6467],[2344.562,17.6787],[2348.31,17.6835],[2352.059,17.6408],[2355.807,17.5791],[2359.556,17.5269],[2363.297,17.478],[2370.778,17.3549],[2374.403,17.2963],[2378.028,17.2303],[2381.653,17.1586],[2385.278,17.083],[2388.903,17.0051],[2392.528,16.9267],[2396.153,16.8494],[2399.778,16.7749],[2449.778,15.7749],[2453.281,15.6802],[2456.783,15.5531],[2460.286,15.3991],[2463.789,15.2242],[2467.291,15.0339],[2470.794,14.8341],[2474.297,14.6304],[2477.799,14.4287],[2481.302,14.2346],[2484.805,14.0539],[2488.651,13.8552],[2492.497,13.6094],[2496.343,13.3227],[2500.189,13.0011],[2504.036,12.6509],[2507.882,12.2781],[2511.728,11.8889],[2515.574,11.4895],[2519.42,11.086],[2523.266,10.6845],[2527.113,10.2913],[2530.959,9.9124],[2534.805,9.5539],[2538.68,9.238],[2542.555,8.9836],[2546.43,8.7842],[2550.305,8.6336],[2554.18,8.5254],[2558.055,8.4532],[2561.93,8.4106],[2565.805,8.3914],[2569.68,8.3891],[2573.555,8.3975],[2577.43,8.41],[2581.305,8.4205],[2585.18,8.4224],[2589.055,8.4096],[2592.93,8.3755],[2596.805,8.3139],[2600.762,8.2729],[2604.719,8.304],[2608.676,8.3996],[2612.632,8.5523],[2616.589,8.7547],[2620.546,8.9993],[2624.503,9.2787],[2628.46,9.5854],[2632.417,9.912],[2636.374,10.251],[2640.331,10.5949],[2644.288,10.9364],[2648.244,11.2679],[2652.201,11.582],[2656.158,11.8714],[2660.115,12.1284],[2664.015,12.3698],[2667.915,12.6245],[2671.815,12.8901],[2675.715,13.1642],[2679.615,13.4446],[2683.515,13.7289],[2687.415,14.0148],[2691.315,14.2999],[2695.215,14.5819],[2699.115,14.8584],[2702.933,15.1141],[2706.752,15.3494],[2710.57,15.5679],[2714.388,15.7735],[2718.206,15.9699],[2722.024,16.161],[2725.842,16.3505],[2729.661,16.5422],[2733.479,16.7399],[2737.297,16.9473],[2741.115,17.1684],[2744.815,17.3445],[2748.515,17.4526],[2752.215,17.528],[2755.916,17.6065],[2759.616,17.7234],[2763.325,17.8423],[2767.034,17.9136],[2770.743,17.966],[2774.452,18.0278],[2778.078,18.0777],[2781.703,18.1118],[2785.503,18.1136],[2789.303,18.0473],[2793.103,17.9421],[2796.903,17.8272],[2800.703,17.7318],[2804.605,17.6621],[2808.507,17.6104],[2812.409,17.5747],[2816.311,17.5534],[2820.213,17.5444],[2824.114,17.5459],[2828.016,17.5562],[2831.918,17.5732],[2835.82,17.5952],[2839.722,17.6203],[2843.624,17.6466],[2847.526,17.6723],[2851.428,17.6955],[2855.329,17.7144],[2859.231,17.7271],[2863.133,17.7318],[2866.883,17.7078],[2870.633,17.6401],[2874.383,17.5349],[2878.133,17.3984],[2881.883,17.237],[2885.633,17.0568],[2889.383,16.864],[2896.883,16.4661],[2900.633,16.2734],[2904.383,16.0932],[2908.133,15.9318],[2956.133,14.0118],[2959.683,13.8738],[2963.233,13.7596],[2966.782,13.6653],[2970.332,13.5873],[2973.882,13.5218],[2977.431,13.465],[2980.981,13.4132],[2984.531,13.3626],[2988.081,13.3096],[2991.63,13.2503],[2995.18,13.181],[2998.941,13.1271],[3002.702,13.1116],[3006.464,13.1278],[3010.225,13.1689],[3013.986,13.2281],[3017.747,13.2986],[3021.509,13.3736],[3025.27,13.4464],[3029.031,13.5101],[3032.792,13.558],[3036.611,13.5895],[3040.429,13.6091],[3044.247,13.6186],[3048.065,13.6198],[3051.883,13.6148],[3055.702,13.6053],[3059.52,13.5933],[3063.338,13.5807],[3067.156,13.5693],[3070.974,13.5611],[3074.792,13.558],[3097.792,13.558],[3101.639,13.5523],[3105.485,13.5361],[3109.331,13.5109],[3113.177,13.4779],[3117.023,13.4385],[3120.869,13.3941],[3124.716,13.3461],[3128.562,13.2958],[3132.408,13.2446],[3136.254,13.1938],[3140.1,13.1449],[3143.946,13.0992],[3147.792,13.058],[3151.667,13.0145],[3155.542,12.9623],[3159.417,12.9022],[3163.292,12.8352],[3167.167,12.762],[3171.042,12.6838],[3174.917,12.6013],[3178.792,12.5155],[3182.667,12.4272],[3186.542,12.3375],[3190.417,12.2471],[3194.292,12.157],[3198.167,12.0682],[3202.042,11.9814],[3205.917,11.8977],[3209.792,11.818],[3213.667,11.7358],[3217.542,11.6448],[3221.417,11.546],[3225.292,11.4402],[3229.167,11.3283],[3233.042,11.2113],[3236.917,11.09],[3240.792,10.9655],[3244.667,10.8385],[3248.542,10.71],[3252.417,10.5808],[3256.292,10.452],[3260.167,10.3244],[3264.042,10.1989],[3267.917,10.0765],[3271.792,9.958],[3360.792,7.288],[3364.721,7.1809],[3368.65,7.0939],[3372.578,7.0246],[3376.507,6.9705],[3380.435,6.9292],[3384.364,6.8983],[3388.292,6.8755],[3392.221,6.8582],[3396.15,6.8442],[3400.078,6.831],[3404.007,6.8161],[3407.935,6.7973],[3411.864,6.772],[3415.792,6.738],[3419.729,6.6887],[3423.665,6.6232],[3427.601,6.5452],[3431.537,6.4585],[3435.473,6.3668],[3439.41,6.2738],[3443.346,6.1834],[3447.282,6.0992],[3479.392,5.3801],[3516.041,4.6359],[3519.617,4.5534],[3523.194,4.4641],[3526.77,4.3687],[3530.347,4.2676],[3533.923,4.1612],[3537.5,4.0501],[3541.076,3.9348],[3544.652,3.8157],[3548.229,3.6933],[3551.805,3.5682],[3555.382,3.4408],[3558.958,3.3116],[3562.535,3.181],[3566.111,3.0497],[3569.688,2.918],[3573.264,2.7865],[3576.84,2.6557],[3580.417,2.526],[3583.993,2.3979],[3587.57,2.2719],[3591.146,2.1486],[3594.723,2.0284],[3598.626,1.9248],[3602.529,1.8458],[3606.432,1.7874],[3610.335,1.7458],[3614.238,1.7171],[3618.141,1.6974],[3622.044,1.6829],[3625.947,1.6697],[3629.851,1.6539],[3633.754,1.6316],[3637.657,1.599],[3641.571,1.5659],[3645.486,1.5446],[3649.4,1.5343],[3653.315,1.5344],[3657.23,1.544],[3661.144,1.5624],[3665.059,1.5889],[3668.973,1.6227],[3672.888,1.663],[3676.802,1.7091],[3680.717,1.7602],[3684.631,1.8156],[3688.546,1.8745],[3692.461,1.9362],[3696.375,2.0],[3700.29,2.0649],[3704.204,2.1304],[3708.119,2.1956],[3712.033,2.2598],[3715.948,2.3223],[3719.863,2.3822],[3723.777,2.4389],[3727.692,2.4915],[3731.606,2.5394],[3735.521,2.5817],[3739.321,2.5817],[3743.167,2.5731],[3747.013,2.548],[3750.859,2.508],[3754.705,2.4543],[3758.552,2.3883],[3762.398,2.3113],[3766.244,2.2249],[3770.09,2.1302],[3773.936,2.0287],[3777.782,1.9217],[3781.629,1.8107],[3785.475,1.6969],[3793.167,1.4665],[3797.013,1.3528],[3800.859,1.2417],[3804.705,1.1347],[3808.552,1.0332],[3812.398,0.9386],[3816.244,0.8521],[3820.09,0.7751],[3823.936,0.7091],[3827.782,0.6554],[3831.629,0.6154],[3835.475,0.5904],[3839.321,0.5817],[3843.13,0.5779],[3846.94,0.5669],[3850.749,0.5495],[3854.559,0.5264],[3858.368,0.4985],[3862.178,0.4664],[3865.988,0.4309],[3869.797,0.3928],[3873.607,0.3528],[3877.416,0.3116],[3881.226,0.2701],[3885.035,0.2289],[3888.845,0.1889],[3892.654,0.1508],[3896.464,0.1153],[3900.273,0.0832],[3904.083,0.0553],[3907.892,0.0322],[3911.702,0.0148],[3915.511,0.0038],[3919.321,0.0]]},
"road/corkscrew": {"copyright":"(C) 2005 by Charalampos Alexopoulos","len":3608.45,"segs":[[32.191,0.00650618],[151.8,0.0],[37.743,0.0115607],[184.4,0.0],[3.946,0.030581],[3.946,0.0302297],[3.946,0.0298864],[3.946,0.0295508],[3.946,0.0292227],[3.946,0.0289017],[3.946,0.0285878],[3.946,0.0282805],[3.946,0.0279799],[3.946,0.0276855],[3.946,0.0273973],[3.946,0.027115],[3.946,0.0268384],[3.946,0.0265675],[3.946,0.0263019],[3.946,0.0260417],[8.6,0.0],[3.673,0.0416667],[3.673,0.0383142],[3.673,0.035461],[3.673,0.0330033],[3.673,0.0308642],[3.673,0.0289855],[3.673,0.0273224],[3.673,0.0258398],[3.673,0.0245098],[3.673,0.02331],[3.673,0.0222222],[3.673,0.0212314],[3.673,0.0203252],[3.673,0.0194932],[3.673,0.0187266],[3.673,0.018018],[3.673,0.0173611],[48.0,0.0],[3.33,-0.00946074],[3.33,-0.00862597],[3.33,-0.00792656],[3.33,-0.00733207],[3.33,-0.00682053],[3.33,-0.00637571],[3.33,-0.00598536],[3.33,-0.00564006],[3.33,-0.00533242],[3.33,-0.0050566],[3.33,-0.00480792],[3.33,-0.00458254],[3.33,-0.00437736],[3.33,-0.00418976],[3.33,-0.00401757],[3.33,-0.00385899],[3.33,-0.00371244],[3.33,-0.00357662],[3.33,-0.00345039],[3.33,-0.00333276],[3.33,-0.00322289],[3.33,-0.00312003],[3.33,-0.00302353],[3.33,-0.00293283],[3.33,-0.00284741],[3.33,-0.00276682],[3.33,-0.00269067],[3.33,-0.0026186],[3.33,-0.00255029],[3.33,-0.00248545],[3.33,-0.00242383],[3.33,-0.00236518],[37.5,0.0],[3.649,-0.0226244],[3.649,-0.0225705],[3.649,-0.0225169],[3.649,-0.0224635],[3.649,-0.0224104],[3.649,-0.0223575],[3.649,-0.0223048],[3.649,-0.0222524],[3.649,-0.0222003],[3.649,-0.0221484],[3.727,-0.0221484],[3.727,-0.0220967],[3.727,-0.0220453],[3.727,-0.0219941],[3.727,-0.0219432],[3.727,-0.0218925],[3.727,-0.021842],[3.727,-0.0217918],[3.727,-0.0217418],[3.727,-0.021692],[188.3,0.0],[4.955,-0.0130039],[4.955,-0.0132521],[4.955,-0.0135099],[4.955,-0.0137779],[4.955,-0.0140568],[4.955,-0.0143472],[4.955,-0.0146499],[4.955,-0.0149656],[4.955,-0.0152952],[4.955,-0.0156397],[4.955,-0.016],[4.304,-0.016],[4.304,-0.0167785],[4.304,-0.0176367],[4.304,-0.0185874],[4.304,-0.0196464],[4.304,-0.0208333],[122.1,0.0],[92.811,-0.00385505],[186.4,0.0],[3.682,0.0138889],[3.682,0.0142544],[3.682,0.0146396],[3.682,0.0150463],[3.682,0.0154762],[3.682,0.0159314],[3.682,0.0164141],[3.682,0.0169271],[3.682,0.0174731],[3.682,0.0180556],[3.682,0.0186782],[3.682,0.0193452],[3.682,0.0200617],[3.682,0.0208333],[3.698,0.0208333],[3.698,0.0197027],[3.698,0.0186884],[3.698,0.0177735],[3.698,0.0169439],[3.698,0.0161884],[3.698,0.0154973],[3.698,0.0148629],[3.698,0.0142783],[3.698,0.013738],[3.698,0.0132371],[3.698,0.0127714],[3.698,0.0123374],[3.698,0.0119319],[3.698,0.0115522],[3.698,0.0111959],[3.698,0.010861],[3.698,0.0105455],[3.698,0.0102478],[3.698,0.00996648],[3.698,0.00970018],[3.698,0.00944774],[3.698,0.0092081],[304.6,0.0],[31.667,0.0297619],[70.1,0.0],[25.159,0.0104058],[28.8,0.0],[73.78,0.00260213],[47.1,0.0],[33.538,-0.0020816],[50.307,0.0020816],[72.1,0.0],[3.561,-0.016],[3.561,-0.0134849],[3.561,-0.0116531],[3.561,-0.0102594],[3.561,-0.0091635],[3.561,-0.00827912],[3.561,-0.00755043],[3.561,-0.00693963],[52.8,0.0],[3.432,0.0315457],[3.432,0.0333148],[3.432,0.0352941],[3.432,0.0375235],[3.432,0.0400534],[3.432,0.0429492],[3.432,0.0462963],[3.588,0.0462963],[3.588,0.0548446],[3.588,0.0672646],[3.588,0.0869565],[13.5,0.0],[3.378,-0.0694444],[3.378,-0.0578704],[3.378,-0.0496032],[3.378,-0.0434028],[3.378,-0.0385802],[3.378,-0.0347222],[3.378,-0.0315657],[3.378,-0.0289352],[3.378,-0.0267094],[3.378,-0.0248016],[3.378,-0.0231481],[38.4,0.0],[38.235,-0.00867303],[3.258,0.00693963],[3.258,0.0074355],[3.258,0.00800769],[3.258,0.00867528],[3.258,0.00946432],[3.258,0.0104112],[3.258,0.0115687],[3.258,0.0130157],[3.258,0.0148765],[3.258,0.0173581],[3.258,0.0208333],[25.0,0.0],[5.636,0.0138696],[5.636,0.0138141],[5.636,0.0137589],[5.636,0.0137043],[5.636,0.01365],[5.636,0.0135962],[5.636,0.0135428],[5.636,0.0134898],[5.636,0.0134372],[5.636,0.0133851],[5.636,0.0133333],[5.842,0.0133333],[5.842,0.0132837],[5.842,0.0132345],[5.842,0.0131857],[5.842,0.0131372],[5.842,0.013089],[5.842,0.0130412],[5.842,0.0129938],[5.842,0.0129467],[5.842,0.0128999],[5.842,0.0128535],[158.5,0.0],[5.694,-0.0173611],[5.694,-0.0174825],[5.694,-0.0176056],[5.694,-0.0177305],[5.694,-0.0178571],[5.694,-0.0179856],[5.694,-0.0181159],[5.452,-0.0181159],[5.452,-0.0182482],[5.452,-0.0183824],[5.452,-0.0185185],[5.452,-0.0186567],[5.452,-0.018797],[5.452,-0.0189394],[228.165,0.0],[6.494,0.0498878],[6.494,0.052158],[6.494,0.0546448],[6.265,0.0546448],[6.265,0.0541345],[6.265,0.0536337],[321.619,0.0]],"turn":6.28319,"width":12.0,"z":[[0.0,0.0],[5.365,0.0176],[10.73,0.0656],[16.095,0.1368],[21.461,0.2241],[26.826,0.3204],[32.191,0.4185],[40.18,0.5615],[48.17,0.7031],[56.159,0.8435],[64.149,0.9831],[72.138,1.122],[80.128,1.2606],[88.117,1.3991],[96.107,1.5378],[104.096,1.6769],[112.086,1.8167],[120.075,1.9576],[128.065,2.0996],[136.054,2.2431],[144.043,2.3885],[152.033,2.5358],[160.022,2.6855],[168.012,2.8377],[176.001,2.9927],[183.991,3.1509],[187.765,3.2349],[191.539,3.332],[195.314,3.4368],[199.088,3.5434],[202.862,3.6463],[206.636,3.7397],[210.411,3.818],[214.185,3.8755],[217.959,3.9067],[221.734,3.9057],[229.234,3.8698],[236.734,3.8354],[244.234,3.8006],[251.734,3.7632],[259.234,3.7212],[266.734,3.6723],[274.234,3.6145],[281.734,3.5457],[289.121,3.4747],[296.509,3.4063],[303.896,3.3355],[311.284,3.2576],[318.671,3.1677],[326.059,3.0609],[333.446,2.9325],[340.834,2.7774],[348.089,2.6066],[355.345,2.4283],[362.6,2.2429],[369.856,2.0512],[377.111,1.8535],[384.367,1.6504],[391.622,1.4425],[398.878,1.2303],[406.134,1.0143],[469.267,-0.8843],[473.567,-1.0187],[477.867,-1.1423],[481.54,-1.2353],[485.213,-1.3179],[488.886,-1.3909],[492.559,-1.4549],[496.233,-1.5108],[499.906,-1.5593],[503.579,-1.601],[507.252,-1.6368],[510.925,-1.6673],[514.598,-1.6934],[518.271,-1.7157],[521.944,-1.7349],[525.617,-1.7519],[529.291,-1.7673],[532.964,-1.782],[536.637,-1.7965],[540.31,-1.8117],[547.167,-1.8354],[554.024,-1.8531],[560.881,-1.8662],[567.738,-1.8766],[574.596,-1.8858],[581.453,-1.8956],[588.31,-1.9077],[591.64,-1.9157],[594.97,-1.9241],[598.3,-1.933],[601.63,-1.9422],[604.96,-1.9517],[608.29,-1.9615],[611.62,-1.9714],[614.95,-1.9816],[618.281,-1.9919],[621.611,-2.0022],[624.941,-2.0126],[628.271,-2.0229],[631.601,-2.0332],[634.931,-2.0434],[638.261,-2.0535],[641.591,-2.0633],[644.921,-2.0729],[648.251,-2.0822],[651.581,-2.0912],[654.911,-2.0998],[658.241,-2.108],[661.572,-2.1157],[664.902,-2.1228],[668.232,-2.1295],[671.562,-2.1355],[674.892,-2.1408],[678.222,-2.1455],[681.552,-2.1494],[684.882,-2.1525],[688.212,-2.1548],[691.542,-2.1562],[694.872,-2.1567],[702.372,-2.1462],[709.872,-2.1207],[717.372,-2.0892],[724.872,-2.0607],[732.372,-2.0442],[916.127,-1.8604],[923.957,-1.8555],[931.787,-1.8554],[939.617,-1.8588],[947.447,-1.8642],[955.277,-1.8702],[963.107,-1.8755],[970.937,-1.8785],[978.767,-1.878],[986.597,-1.8724],[994.427,-1.8604],[999.383,-1.8479],[1004.338,-1.8307],[1009.293,-1.8095],[1014.248,-1.7851],[1019.204,-1.7582],[1024.159,-1.7297],[1029.114,-1.7001],[1034.069,-1.6703],[1039.025,-1.6409],[1043.98,-1.6129],[1048.935,-1.5867],[1053.239,-1.5656],[1061.848,-1.5249],[1066.152,-1.5038],[1070.456,-1.4813],[1074.761,-1.4566],[1081.971,-1.4119],[1089.181,-1.3648],[1096.391,-1.3157],[1103.601,-1.2651],[1110.811,-1.2132],[1118.021,-1.1607],[1125.231,-1.1078],[1132.441,-1.0551],[1139.651,-1.003],[1146.861,-0.9519],[1154.003,-0.9046],[1161.146,-0.8618],[1168.289,-0.8215],[1175.432,-0.7822],[1182.575,-0.7419],[1189.718,-0.6991],[1196.861,-0.6519],[1204.595,-0.5948],[1212.329,-0.5328],[1220.063,-0.4677],[1235.532,-0.3342],[1243.266,-0.269],[1251.001,-0.2071],[1258.735,-0.15],[1266.469,-0.0993],[1274.203,-0.0567],[1281.938,-0.0238],[1289.672,-0.0022],[1297.439,0.0017],[1305.205,-0.0151],[1312.972,-0.0488],[1320.739,-0.0954],[1328.505,-0.151],[1336.272,-0.2119],[1344.039,-0.274],[1351.805,-0.3336],[1359.572,-0.3866],[1367.339,-0.4293],[1375.105,-0.4578],[1382.872,-0.4682],[1390.639,-0.4649],[1398.405,-0.4552],[1406.172,-0.4391],[1413.939,-0.4164],[1421.705,-0.3873],[1429.472,-0.3517],[1437.239,-0.3096],[1445.005,-0.2611],[1452.772,-0.2061],[1460.539,-0.1446],[1468.305,-0.0766],[1476.072,-0.0022],[1479.754,0.0363],[1483.435,0.0772],[1487.117,0.1207],[1490.799,0.167],[1494.481,0.2163],[1498.162,0.2689],[1501.844,0.3251],[1505.526,0.385],[1509.208,0.4488],[1512.889,0.5168],[1516.571,0.5893],[1520.253,0.6664],[1523.935,0.7485],[1527.616,0.8356],[1531.314,0.9319],[1535.012,1.0324],[1538.71,1.1369],[1542.408,1.2451],[1546.106,1.3569],[1549.803,1.4721],[1553.501,1.5903],[1557.199,1.7114],[1560.897,1.8351],[1564.595,1.9613],[1568.293,2.0897],[1571.991,2.2201],[1575.688,2.3523],[1579.386,2.4859],[1583.084,2.621],[1586.782,2.7571],[1590.48,2.894],[1594.178,3.0317],[1597.876,3.1697],[1601.573,3.308],[1605.271,3.4463],[1608.969,3.5843],[1612.667,3.7218],[1620.167,4.0073],[1627.667,4.3256],[1635.167,4.657],[1642.667,4.9818],[1732.667,8.7618],[1739.887,9.0696],[1747.107,9.3845],[1754.327,9.7034],[1761.547,10.0233],[1768.767,10.3412],[1775.987,10.654],[1783.207,10.9588],[1790.427,11.2524],[1797.647,11.5319],[1804.867,11.7942],[1812.36,12.0497],[1819.854,12.2927],[1827.347,12.5244],[1834.84,12.7463],[1842.334,12.9599],[1849.827,13.1664],[1857.32,13.3674],[1864.814,13.5641],[1872.307,13.7581],[1887.294,14.1432],[1894.787,14.3372],[1902.28,14.5339],[1909.774,14.7349],[1917.267,14.9414],[1922.545,15.08],[1927.823,15.2053],[1933.101,15.3254],[1938.379,15.4481],[1943.656,15.5814],[1948.934,15.7331],[1956.723,15.9638],[1964.512,16.1818],[1972.301,16.4004],[1980.09,16.6328],[1987.879,16.8923],[1995.668,17.1922],[2003.457,17.5458],[2011.245,17.9663],[2019.034,18.467],[2024.066,18.8504],[2029.098,19.2801],[2034.13,19.732],[2039.161,20.1818],[2044.193,20.6055],[2051.393,21.1446],[2058.593,21.6351],[2065.793,22.1148],[2072.993,22.6215],[2080.371,23.1502],[2087.749,23.6521],[2095.127,24.1386],[2102.505,24.6213],[2109.883,25.1116],[2117.261,25.6211],[2124.639,26.1613],[2132.017,26.7438],[2139.396,27.3799],[2146.774,28.0813],[2154.624,28.8848],[2162.474,29.721],[2170.324,30.5834],[2178.174,31.4655],[2186.024,32.3606],[2193.874,33.2623],[2200.581,34.0672],[2213.996,35.7575],[2220.704,36.5624],[2227.412,37.2868],[2234.599,37.929],[2241.785,38.4403],[2248.972,38.8542],[2256.159,39.2041],[2263.346,39.5235],[2270.532,39.8459],[2277.719,40.2047],[2284.929,40.5788],[2292.139,40.928],[2299.349,41.2604],[2306.559,41.5844],[2313.769,41.908],[2320.979,42.2396],[2328.189,42.5874],[2335.399,42.9595],[2342.609,43.3642],[2349.819,43.8097],[2353.38,44.08],[2356.94,44.382],[2360.501,44.6995],[2364.062,45.0165],[2367.622,45.3167],[2371.183,45.584],[2374.743,45.8022],[2378.304,45.9552],[2382.075,46.0633],[2385.847,46.1608],[2389.618,46.2468],[2393.39,46.3203],[2397.161,46.3804],[2400.933,46.4262],[2404.704,46.4568],[2408.475,46.4712],[2412.247,46.4685],[2416.018,46.4478],[2419.79,46.4081],[2423.561,46.3486],[2427.333,46.2683],[2431.104,46.1664],[2434.536,46.0339],[2437.968,45.8545],[2441.4,45.6409],[2444.833,45.406],[2448.265,45.1625],[2451.697,44.9233],[2455.129,44.7012],[2458.717,44.484],[2462.305,44.2737],[2465.894,44.0497],[2469.482,43.7913],[2472.857,43.5185],[2476.232,43.2049],[2479.607,42.8538],[2482.982,42.4683],[2486.36,42.0132],[2489.739,41.5521],[2493.117,41.0872],[2496.496,40.6208],[2499.874,40.1552],[2503.253,39.6926],[2506.631,39.2352],[2510.009,38.7854],[2513.388,38.3453],[2516.766,37.9173],[2520.145,37.5036],[2527.825,36.7221],[2535.505,35.9977],[2543.185,35.2954],[2550.865,34.5803],[2558.545,33.8172],[2564.007,33.2353],[2569.469,32.6329],[2574.931,32.0207],[2580.393,31.4094],[2585.855,30.8097],[2591.318,30.2322],[2596.78,29.6878],[2600.037,29.3359],[2603.295,28.9835],[2606.552,28.632],[2609.81,28.2828],[2613.068,27.9375],[2616.325,27.5974],[2619.583,27.264],[2622.84,26.9388],[2626.098,26.6232],[2629.356,26.3186],[2632.613,26.0266],[2638.863,25.5742],[2645.113,25.1703],[2651.363,24.7821],[2657.613,24.3766],[2663.249,23.9937],[2668.884,23.6109],[2674.52,23.2276],[2680.156,22.8427],[2685.792,22.4555],[2691.427,22.0651],[2697.063,21.6708],[2702.699,21.2715],[2708.334,20.8666],[2713.97,20.4552],[2719.606,20.0364],[2725.448,19.5883],[2731.29,19.1233],[2737.132,18.6457],[2742.974,18.16],[2748.816,17.6703],[2754.658,17.1812],[2760.5,16.6968],[2766.342,16.2217],[2772.184,15.76],[2778.026,15.3163],[2783.868,14.8947],[2790.726,14.4328],[2797.583,14.0008],[2804.44,13.5895],[2811.297,13.1897],[2818.154,12.7921],[2825.011,12.3875],[2831.868,11.9667],[2839.368,11.4919],[2846.868,11.0134],[2854.368,10.5323],[2869.368,9.5678],[2876.868,9.0867],[2884.146,8.6116],[2891.424,8.1225],[2905.98,7.1302],[2913.257,6.641],[2920.535,6.1659],[2927.813,5.7118],[2935.091,5.2857],[2942.368,4.8947],[2948.063,4.6189],[2953.757,4.3691],[2959.451,4.1405],[2965.145,3.9282],[2970.839,3.7272],[2976.533,3.5327],[2982.227,3.3399],[2987.679,3.1544],[2993.131,2.9713],[2998.582,2.7947],[3004.034,2.6286],[3009.486,2.4769],[3014.937,2.3437],[3020.389,2.233],[3028.201,2.098],[3036.014,1.9737],[3043.826,1.8589],[3051.639,1.7525],[3059.451,1.6535],[3067.264,1.5606],[3075.076,1.4729],[3082.889,1.3892],[3090.701,1.3085],[3098.514,1.2296],[3106.326,1.1514],[3114.139,1.0728],[3121.951,0.9928],[3129.764,0.9102],[3137.576,0.824],[3145.389,0.733],[3153.069,0.6401],[3160.749,0.5462],[3168.429,0.4517],[3176.109,0.357],[3183.789,0.2626],[3191.469,0.169],[3199.149,0.0766],[3206.829,-0.0141],[3214.509,-0.1027],[3222.189,-0.1886],[3228.78,-0.2545],[3235.372,-0.3139],[3241.963,-0.3765],[3248.554,-0.4523],[3268.036,-0.7059],[3286.831,-0.9502],[3292.831,-1.0449],[3304.831,-1.2742],[3312.133,-1.4151],[3319.436,-1.5704],[3326.738,-1.7339],[3334.041,-1.8991],[3341.343,-2.0598],[3348.646,-2.2095],[3355.948,-2.3419],[3363.251,-2.4506],[3370.553,-2.5293],[3377.856,-2.5715],[3385.615,-2.5877],[3393.373,-2.5901],[3401.132,-2.5796],[3408.89,-2.5567],[3416.649,-2.5222],[3424.408,-2.4768],[3432.166,-2.4212],[3439.925,-2.3561],[3447.683,-2.2823],[3455.442,-2.2005],[3463.201,-2.1113],[3470.959,-2.0154],[3478.718,-1.9137],[3486.477,-1.8067],[3494.235,-1.6952],[3501.994,-1.58],[3509.752,-1.4616],[3517.511,-1.3409],[3525.27,-1.2185],[3533.028,-1.0952],[3540.787,-0.9716],[3548.546,-0.8485],[3556.304,-0.7266],[3564.063,-0.6065],[3571.821,-0.4891],[3579.58,-0.375],[3587.339,-0.2649],[3595.097,-0.1595],[3602.856,-0.0596],[3608.45,0.0029]]},
"road/e-track-1": {"copyright":"(C) 2000-2005 by Eric Espie, Bernhard Wymann","len":3243.644,"segs":[[250.0,0.0],[62.832,0.025],[418.879,0.005],[200.0,0.0],[209.44,-0.01],[20.0,0.0],[47.124,-0.0333333],[200.0,0.0],[78.54,0.02],[20.0,0.0],[78.54,-0.02],[200.0,0.0],[62.832,0.025],[39.27,0.04],[300.0,0.0],[261.799,0.002],[104.72,0.005],[52.36,0.01],[23.562,0.0666667],[23.562,-0.0666667],[30.0,0.0],[23.562,-0.0666667],[23.562,0.0666667],[242.869,0.00646767],[270.192,0.0]],"turn":6.28319,"width":15.0,"z":[[0.0,0.0],[250.0,0.0],[255.236,0.0251],[260.472,0.096],[265.708,0.2062],[270.944,0.3491],[276.18,0.5181],[281.416,0.7069],[286.652,0.9087],[297.124,1.3254],[302.36,1.5272],[307.596,1.7159],[312.832,1.885],[321.209,2.1412],[329.587,2.4069],[337.965,2.6815],[346.342,2.9643],[354.72,3.2547],[363.097,3.5522],[371.475,3.8561],[379.852,4.1658],[388.23,4.4808],[396.608,4.8004],[404.985,5.124],[413.363,5.451],[421.74,5.7808],[430.118,6.1129],[438.496,6.4465],[446.873,6.7812],[455.251,7.1163],[463.628,7.4512],[472.006,7.7852],[480.383,8.1179],[488.761,8.4485],[497.139,8.7766],[505.516,9.1014],[513.894,9.4224],[522.271,9.7389],[530.649,10.0505],[539.027,10.3564],[547.404,10.6561],[555.782,10.9489],[564.159,11.2343],[572.537,11.5117],[580.914,11.7804],[589.292,12.0399],[597.67,12.2895],[606.047,12.5287],[614.425,12.7568],[622.802,12.9732],[631.18,13.1774],[639.557,13.3687],[647.935,13.5465],[656.313,13.7103],[664.69,13.8594],[673.068,13.9932],[681.445,14.1111],[689.823,14.2126],[698.201,14.2969],[706.578,14.3636],[714.956,14.4119],[723.333,14.4414],[731.711,14.4513],[736.711,14.4247],[741.711,14.3466],[746.711,14.2197],[751.711,14.0467],[756.711,13.8304],[761.711,13.5734],[766.711,13.2785],[771.711,12.9484],[776.711,12.5858],[781.711,12.1933],[786.711,11.7738],[791.711,11.3298],[796.711,10.8642],[801.711,10.3797],[806.711,9.8788],[811.711,9.3645],[816.711,8.8392],[821.711,8.3059],[826.711,7.7671],[836.711,6.6842],[841.711,6.1454],[846.711,5.6121],[851.711,5.0869],[856.711,4.5725],[861.711,4.0717],[866.711,3.5871],[871.711,3.1215],[876.711,2.6776],[881.711,2.258],[886.711,1.8656],[891.711,1.5029],[896.711,1.1728],[901.711,0.8779],[906.711,0.621],[911.711,0.4046],[916.711,0.2317],[921.711,0.1048],[926.711,0.0266],[931.711,0.0],[1208.274,0.0],[1213.274,0.0074],[1218.274,0.0293],[1223.274,0.065],[1228.274,0.114],[1233.274,0.1758],[1238.274,0.2498],[1243.274,0.3353],[1248.274,0.432],[1253.274,0.5392],[1258.274,0.6562],[1263.274,0.7827],[1268.274,0.918],[1273.274,1.0615],[1278.274,1.2127],[1283.274,1.3711],[1288.274,1.536],[1293.274,1.7069],[1298.274,1.8832],[1303.274,2.0645],[1308.274,2.25],[1313.274,2.4393],[1318.274,2.6318],[1323.274,2.8268],[1328.274,3.024],[1333.274,3.2227],[1338.274,3.4223],[1343.274,3.6222],[1348.274,3.822],[1353.274,4.021],[1358.274,4.2188],[1363.274,4.4146],[1368.274,4.608],[1373.274,4.7984],[1378.274,4.9852],[1383.274,5.168],[1388.274,5.346],[1393.274,5.5188],[1398.274,5.6858],[1403.274,5.8463],[1408.274,6.0],[1785.354,17.3124],[1791.637,17.4651],[1797.92,17.5537],[1804.203,17.5895],[1810.487,17.5838],[1816.77,17.548],[1823.053,17.4933],[1829.336,17.4311],[1835.619,17.3727],[1841.903,17.3294],[1848.186,17.3124],[1853.094,17.2894],[1858.003,17.2265],[1862.912,17.1329],[1867.821,17.0179],[1872.729,16.8905],[1877.638,16.7602],[1882.547,16.6359],[1887.456,16.527],[1892.456,16.3894],[1897.456,16.1822],[1902.456,15.9137],[1907.456,15.5922],[1912.456,15.2259],[1917.456,14.8232],[1922.456,14.3923],[1927.456,13.9415],[1932.456,13.4791],[1937.456,13.0135],[1942.456,12.5529],[1947.456,12.1055],[1952.456,11.6797],[1957.456,11.2838],[1962.456,10.9261],[1967.456,10.6148],[1972.456,10.3583],[1977.456,10.1648],[1982.456,10.0426],[1987.456,10.0],[1992.456,10.056],[1997.456,10.208],[2002.456,10.432],[2007.456,10.704],[2017.456,11.296],[2022.456,11.568],[2027.456,11.792],[2032.456,11.944],[2037.456,12.0],[2042.456,11.924],[2047.456,11.712],[2052.456,11.388],[2057.456,10.976],[2062.456,10.5],[2067.456,9.984],[2072.456,9.452],[2077.456,8.928],[2082.456,8.436],[2087.456,8.0],[2092.456,7.581],[2097.456,7.128],[2102.456,6.647],[2107.456,6.144],[2112.456,5.625],[2117.456,5.096],[2122.456,4.563],[2127.456,4.032],[2132.456,3.509],[2137.456,3.0],[2142.456,2.511],[2147.456,2.048],[2152.456,1.617],[2157.456,1.224],[2162.456,0.875],[2167.456,0.576],[2172.456,0.333],[2177.456,0.152],[2182.456,0.039],[2187.456,0.0],[2194.001,0.0277],[2200.546,0.1088],[2207.091,0.2405],[2213.636,0.42],[2220.181,0.6445],[2226.726,0.9113],[2233.271,1.2173],[2239.816,1.56],[2246.361,1.9364],[2252.906,2.3438],[2259.45,2.7792],[2265.995,3.24],[2272.54,3.7233],[2279.085,4.2262],[2285.63,4.7461],[2292.175,5.28],[2298.72,5.8252],[2305.265,6.3788],[2311.81,6.938],[2324.9,8.062],[2331.445,8.6213],[2337.99,9.1748],[2344.535,9.72],[2351.08,10.2539],[2357.625,10.7737],[2364.17,11.2767],[2370.715,11.76],[2377.26,12.2208],[2383.805,12.6562],[2390.35,13.0636],[2396.895,13.44],[2403.44,13.7827],[2409.985,14.0887],[2416.53,14.3555],[2423.075,14.58],[2429.62,14.7595],[2436.165,14.8913],[2442.71,14.9723],[2449.255,15.0],[2454.491,14.9949],[2459.727,14.9801],[2464.963,14.9564],[2470.199,14.9246],[2475.435,14.8855],[2480.671,14.8398],[2485.907,14.7883],[2491.143,14.7319],[2496.379,14.6713],[2501.615,14.6073],[2506.851,14.5407],[2512.087,14.4722],[2517.323,14.4027],[2522.559,14.3329],[2527.795,14.2637],[2533.031,14.1958],[2538.267,14.1299],[2543.503,14.0669],[2548.739,14.0076],[2553.975,13.9528],[2730.582,12.1867],[2742.726,11.9888],[2754.869,11.6488],[2767.013,11.1832],[2779.156,10.6084],[2791.3,9.941],[2803.443,9.1974],[2815.587,8.394],[2827.73,7.5473],[2839.874,6.6737],[2852.017,5.7898],[2864.16,4.9119],[2876.304,4.0566],[2888.447,3.2402],[2900.591,2.4793],[2912.734,1.7903],[2924.878,1.1897],[2937.021,0.6939],[2949.165,0.3194],[2961.308,0.0826],[2973.452,0.0],[3243.644,0.0]]},
"road/e-track-2": {"copyright":"(C) 2000, 2013 by B.Wymann, Eric Espie","len":5380.548,"segs":[[600.0,0.0],[122.173,0.005],[61.087,0.01],[68.068,0.0166667],[18.326,0.0333333],[60.0,0.0],[23.562,0.0333333],[60.0,0.0],[78.54,-0.01],[270.0,0.0],[78.54,0.01],[50.0,0.0],[70.686,-0.0333333],[50.0,0.0],[61.087,-0.02],[50.0,0.0],[43.633,0.02],[50.0,0.0],[21.817,-0.02],[50.0,0.0],[69.813,-0.02],[120.0,0.0],[34.034,0.0333333],[261.799,0.00333333],[52.36,-0.0333333],[36.652,0.0142857],[47.124,0.0333333],[125.664,0.0125],[150.0,0.0],[2.889,0.01],[2.889,0.0100791],[2.889,0.0101594],[2.889,0.010241],[2.889,0.0103239],[2.889,0.0104082],[2.889,0.0104938],[2.889,0.0105809],[2.889,0.0106695],[2.889,0.0107595],[2.889,0.0108511],[2.889,0.0109442],[2.889,0.011039],[2.889,0.0111354],[2.889,0.0112335],[2.889,0.0113333],[2.889,0.011435],[2.889,0.0115385],[2.889,0.0116438],[2.889,0.0117512],[2.889,0.0118605],[2.889,0.0119718],[2.889,0.0120853],[2.889,0.012201],[2.889,0.0123188],[2.889,0.012439],[2.889,0.0125616],[2.889,0.0126866],[2.889,0.0128141],[2.889,0.0129442],[2.889,0.0130769],[2.889,0.0132124],[2.889,0.0133508],[2.889,0.0134921],[2.889,0.0136364],[2.889,0.0137838],[2.889,0.0139344],[2.889,0.0140884],[2.889,0.0142458],[2.889,0.0144068],[2.889,0.0145714],[2.889,0.0147399],[2.889,0.0149123],[2.889,0.0150888],[2.889,0.0152695],[2.889,0.0154545],[2.889,0.0156442],[2.889,0.0158385],[2.889,0.0160377],[2.889,0.016242],[2.889,0.0164516],[2.889,0.0166667],[62.1,0.0],[62.832,-0.05],[50.0,0.0],[4.076,0.01],[4.076,0.00948052],[4.076,0.00901235],[4.076,0.00858824],[4.076,0.00820225],[4.076,0.00784946],[4.076,0.00752577],[4.076,0.00722772],[4.076,0.00695238],[4.076,0.00669725],[4.076,0.00646018],[4.076,0.00623932],[4.076,0.00603306],[4.076,0.00584],[4.076,0.00565891],[4.076,0.00548872],[4.076,0.00532847],[4.076,0.0051773],[4.076,0.00503448],[4.076,0.00489933],[4.076,0.00477124],[4.076,0.00464968],[4.076,0.00453416],[4.076,0.00442424],[4.076,0.00431953],[4.076,0.00421965],[4.076,0.00412429],[4.076,0.00403315],[4.076,0.00394595],[4.076,0.00386243],[4.076,0.00378238],[4.076,0.00370558],[4.076,0.00363184],[4.076,0.00356098],[4.076,0.00349282],[4.076,0.00342723],[4.076,0.00336406],[4.076,0.00330317],[4.076,0.00324444],[4.076,0.00318777],[4.076,0.00313305],[4.076,0.00308017],[4.076,0.00302905],[4.076,0.00297959],[4.076,0.00293173],[4.076,0.00288538],[4.076,0.00284047],[4.076,0.00279693],[4.076,0.00275472],[4.076,0.00271375],[4.076,0.00267399],[4.076,0.00263538],[4.076,0.00259786],[4.076,0.0025614],[4.076,0.00252595],[4.076,0.00249147],[4.076,0.00245791],[4.076,0.00242525],[4.076,0.00239344],[4.076,0.00236246],[4.076,0.00233227],[4.076,0.00230284],[4.076,0.00227414],[4.076,0.00224615],[4.076,0.00221884],[4.076,0.00219219],[4.076,0.00216617],[4.076,0.00214076],[4.076,0.00211594],[4.076,0.00209169],[4.076,0.00206799],[4.076,0.00204482],[4.076,0.00202216],[4.076,0.002],[232.579,0.0],[55.851,0.01],[156.382,-0.00714286],[55.851,0.01],[100.0,0.0],[78.54,0.01],[55.0,0.0],[31.416,0.0333333],[20.0,0.0],[31.416,-0.0333333],[174.171,0.0],[3.859,0.00714286],[3.859,0.00707621],[3.859,0.00701079],[3.859,0.00694656],[3.859,0.00688351],[3.859,0.00682159],[3.859,0.00676077],[3.859,0.00670103],[3.859,0.00664234],[3.859,0.00658466],[3.859,0.00652798],[3.859,0.00647226],[3.859,0.00641749],[3.859,0.00636364],[3.859,0.00631068],[3.859,0.0062586],[3.859,0.00620737],[3.859,0.00615697],[3.859,0.00610738],[3.859,0.00605859],[3.859,0.00601057],[3.859,0.0059633],[3.859,0.00591678],[3.859,0.00587097],[3.859,0.00582586],[3.859,0.00578145],[3.859,0.0057377],[3.859,0.00569462],[3.859,0.00565217],[3.859,0.00561036],[3.859,0.00556916],[3.859,0.00552855],[3.859,0.00548854],[3.859,0.0054491],[3.859,0.00541023],[3.859,0.0053719],[3.859,0.00533411],[3.859,0.00529686],[3.859,0.00526012],[3.859,0.00522388],[3.859,0.00518814],[3.859,0.00515289],[3.859,0.00511811],[3.859,0.0050838],[3.859,0.00504994],[3.859,0.00501654],[3.859,0.00498357],[3.859,0.00495103],[3.859,0.00491892],[3.859,0.00488722],[3.859,0.00485592],[3.859,0.00482503],[3.859,0.00479452],[3.859,0.0047644],[3.859,0.00473465],[3.859,0.00470527],[3.859,0.00467626],[3.859,0.0046476],[3.859,0.00461929],[3.859,0.00459132],[3.859,0.00456369],[3.859,0.00453639],[3.859,0.00450942],[3.859,0.00448276],[3.859,0.00445642],[3.859,0.00443038],[3.859,0.00440465],[3.859,0.00437921],[3.859,0.00435407],[3.859,0.00432921],[3.859,0.00430464],[3.859,0.00428034],[3.859,0.00425631],[3.859,0.00423256],[3.859,0.00420907],[3.859,0.00418583],[3.859,0.00416285],[3.859,0.00414013],[3.859,0.00411765],[3.859,0.00409541],[3.859,0.00407341],[3.859,0.00405165],[3.859,0.00403012],[3.859,0.00400881],[3.859,0.00398773],[3.859,0.00396687],[3.859,0.00394623],[3.859,0.0039258],[3.859,0.00390558],[3.859,0.00388557],[3.859,0.00386576],[3.859,0.00384615],[41.888,0.0166667],[100.0,0.0],[17.453,0.02],[80.0,0.0],[91.63,-0.0142857],[70.686,0.0111111],[221.0,0.0]],"turn":6.28319,"width":12.0,"z":[[0.0,0.0],[226.0,0.0],[231.853,0.0068],[237.706,0.0267],[243.559,0.0592],[249.412,0.1037],[255.265,0.1595],[261.118,0.226],[266.971,0.3027],[272.824,0.3888],[278.676,0.4839],[284.529,0.5873],[290.382,0.6984],[296.235,0.8166],[302.088,0.9412],[307.941,1.0718],[313.794,1.2075],[319.647,1.348],[325.5,1.4925],[331.353,1.6404],[337.206,1.7912],[343.059,1.9442],[348.912,2.0989],[354.765,2.2545],[360.618,2.4105],[366.471,2.5664],[372.324,2.7214],[378.176,2.875],[384.029,3.0266],[389.882,3.1756],[395.735,3.3213],[401.588,3.4632],[407.441,3.6006],[413.294,3.7329],[419.147,3.8596],[425.0,3.98],[427.0,4.02],[432.897,4.1419],[438.793,4.2716],[444.69,4.4085],[450.586,4.5523],[456.483,4.7026],[462.379,4.8588],[468.276,5.0207],[474.172,5.1878],[480.069,5.3597],[485.966,5.5359],[491.862,5.716],[497.759,5.8996],[503.655,6.0863],[509.552,6.2757],[515.448,6.4673],[521.345,6.6608],[527.241,6.8556],[533.138,7.0514],[539.034,7.2478],[544.931,7.4443],[550.828,7.6406],[556.724,7.8361],[562.621,8.0306],[568.517,8.2234],[574.414,8.4144],[580.31,8.6029],[586.207,8.7886],[592.103,8.9711],[598.0,9.15],[600.0,9.21],[604.887,9.3604],[609.774,9.5182],[614.661,9.6829],[619.548,9.854],[624.435,10.031],[629.322,10.2135],[634.208,10.401],[639.095,10.593],[643.982,10.7891],[648.869,10.9888],[653.756,11.1917],[658.643,11.3972],[663.53,11.6048],[668.417,11.8142],[673.304,12.0249],[678.191,12.2363],[683.078,12.448],[687.965,12.6596],[692.852,12.8706],[697.738,13.0804],[702.625,13.2887],[707.512,13.495],[712.399,13.6988],[717.286,13.8996],[722.173,14.0969],[725.991,14.2543],[729.809,14.4203],[733.627,14.594],[737.445,14.7746],[741.263,14.9612],[745.08,15.1528],[748.898,15.3486],[752.716,15.5477],[756.534,15.7492],[760.352,15.9522],[764.17,16.1558],[767.988,16.359],[771.806,16.5611],[775.624,16.7611],[779.442,16.9581],[783.26,17.1512],[786.219,17.2928],[789.179,17.4215],[792.138,17.5373],[795.097,17.6402],[798.057,17.7303],[801.016,17.8075],[803.976,17.8718],[806.935,17.9233],[809.895,17.9619],[812.854,17.9876],[815.814,18.0005],[818.773,18.0005],[821.733,17.9876],[824.692,17.9619],[827.652,17.9233],[830.611,17.8718],[833.571,17.8075],[836.53,17.7303],[839.49,17.6402],[842.449,17.5373],[845.408,17.4215],[848.368,17.2928],[851.327,17.1512],[871.653,16.135],[877.253,15.9401],[882.853,15.8975],[888.453,15.9804],[894.053,16.1618],[899.653,16.415],[905.253,16.7129],[910.853,17.0287],[916.453,17.3356],[922.053,17.6066],[927.653,17.815],[929.653,17.875],[931.617,17.9276],[933.58,17.9688],[935.544,18.0001],[937.507,18.0233],[939.471,18.0399],[941.434,18.0517],[943.398,18.0601],[947.325,18.0738],[949.288,18.0822],[951.252,18.0939],[953.215,18.1106],[959.015,18.1465],[964.815,18.143],[970.615,18.1071],[976.415,18.0456],[982.215,17.9656],[988.015,17.8739],[993.815,17.7776],[999.615,17.6837],[1005.415,17.599],[1011.215,17.5306],[1013.215,17.5106],[1017.142,17.4751],[1021.069,17.447],[1024.996,17.4255],[1028.923,17.41],[1032.85,17.4001],[1036.777,17.3951],[1040.704,17.3944],[1044.631,17.3975],[1048.558,17.4037],[1052.485,17.4124],[1056.412,17.4231],[1060.339,17.4352],[1064.266,17.448],[1068.193,17.4611],[1072.12,17.4738],[1076.047,17.4854],[1079.974,17.4955],[1083.901,17.5035],[1087.828,17.5087],[1091.755,17.5106],[1361.755,17.5106],[1365.682,17.5029],[1369.609,17.4807],[1373.536,17.4452],[1377.463,17.3975],[1381.39,17.3388],[1385.317,17.2702],[1389.244,17.1931],[1393.171,17.1084],[1397.098,17.0175],[1401.025,16.9215],[1404.952,16.8216],[1408.879,16.7189],[1412.806,16.6146],[1416.733,16.51],[1420.66,16.4061],[1424.587,16.3042],[1428.514,16.2054],[1432.441,16.111],[1436.368,16.022],[1440.295,15.9398],[1445.628,15.8667],[1450.962,15.8529],[1456.295,15.8864],[1461.628,15.9556],[1466.962,16.0484],[1477.628,16.2578],[1482.962,16.3506],[1488.295,16.4198],[1490.295,16.4398],[1492.258,16.4605],[1494.222,16.4833],[1496.185,16.5081],[1498.149,16.5348],[1500.112,16.5633],[1502.076,16.5936],[1504.039,16.6255],[1506.003,16.6589],[1507.966,16.6938],[1509.93,16.7301],[1511.893,16.7676],[1513.857,16.8063],[1515.82,16.8461],[1517.784,16.8869],[1519.747,16.9286],[1521.711,16.9711],[1523.674,17.0144],[1525.638,17.0583],[1527.601,17.1027],[1529.565,17.1476],[1531.528,17.1929],[1533.492,17.2384],[1535.455,17.2841],[1539.382,17.3757],[1541.346,17.4214],[1543.309,17.4669],[1545.273,17.5122],[1547.236,17.5571],[1549.2,17.6015],[1551.163,17.6454],[1553.127,17.6887],[1555.09,17.7312],[1557.054,17.7729],[1559.017,17.8137],[1560.981,17.8535],[1566.536,17.9763],[1572.092,18.1196],[1577.647,18.2794],[1583.203,18.4516],[1588.759,18.632],[1599.87,19.001],[1605.425,19.1813],[1610.981,19.3535],[1613.424,19.4287],[1615.868,19.5076],[1618.311,19.5899],[1620.755,19.6755],[1623.198,19.764],[1625.642,19.8552],[1628.085,19.949],[1630.528,20.045],[1632.972,20.1431],[1635.415,20.2429],[1637.859,20.3443],[1640.302,20.4471],[1642.746,20.5509],[1645.189,20.6556],[1647.633,20.7609],[1650.076,20.8666],[1652.52,20.9725],[1654.963,21.0783],[1657.407,21.1838],[1659.85,21.2887],[1662.293,21.3929],[1664.737,21.496],[1667.18,21.5979],[1669.624,21.6983],[1672.067,21.797],[1677.623,22.0308],[1683.178,22.2853],[1688.734,22.5562],[1694.29,22.8395],[1699.845,23.131],[1710.956,23.7222],[1716.512,24.0137],[1722.067,24.297],[1724.491,24.4208],[1726.915,24.5495],[1729.34,24.6828],[1731.764,24.8201],[1734.188,24.961],[1736.612,25.105],[1739.036,25.2517],[1741.46,25.4007],[1743.884,25.5514],[1746.308,25.7035],[1748.732,25.8565],[1753.58,26.1634],[1756.004,26.3164],[1758.428,26.4685],[1760.852,26.6193],[1763.276,26.7682],[1765.701,26.9149],[1771.256,27.2599],[1776.812,27.6255],[1782.367,28.0075],[1787.923,28.4019],[1793.478,28.8045],[1804.589,29.618],[1810.145,30.0206],[1815.701,30.4149],[1818.125,30.5897],[1820.549,30.7735],[1822.973,30.9644],[1825.397,31.1607],[1827.821,31.3606],[1832.669,31.764],[1835.093,31.964],[1837.517,32.1603],[1842.85,32.6291],[1848.184,33.1611],[1858.85,34.2883],[1864.184,34.8204],[1869.517,35.2892],[1874.85,35.6632],[1880.184,35.9107],[1885.517,36.0003],[1887.517,36.0003],[1890.01,35.9863],[1892.504,35.9453],[1894.997,35.8789],[1897.49,35.7886],[1899.984,35.6759],[1902.477,35.5423],[1904.97,35.3894],[1907.464,35.2187],[1909.957,35.0317],[1912.45,34.8299],[1914.944,34.615],[1917.437,34.3883],[1919.93,34.1514],[1922.424,33.9059],[1924.917,33.6532],[1927.41,33.395],[1929.904,33.1327],[1932.397,32.8678],[1934.89,32.602],[1937.384,32.3366],[1939.877,32.0733],[1942.37,31.8135],[1944.864,31.5588],[1947.357,31.3108],[1949.85,31.0709],[1952.344,30.8406],[1954.837,30.6216],[1957.33,30.4152],[1959.33,30.2552],[1965.23,29.7608],[1971.13,29.2263],[1977.03,28.6587],[1982.93,28.0651],[1988.83,27.4527],[1994.73,26.8285],[2000.63,26.1996],[2006.53,25.573],[2012.43,24.9558],[2018.33,24.3552],[2024.23,23.7782],[2030.13,23.2319],[2036.03,22.7233],[2041.93,22.2595],[2047.83,21.8477],[2053.73,21.4949],[2059.63,21.2082],[2065.53,20.9946],[2071.43,20.8612],[2077.33,20.8152],[2111.364,20.8152],[2116.212,20.8117],[2121.061,20.8014],[2125.909,20.7847],[2130.757,20.762],[2135.605,20.7338],[2140.453,20.7003],[2145.301,20.6621],[2150.149,20.6194],[2154.997,20.5728],[2159.846,20.5226],[2164.694,20.4692],[2169.542,20.413],[2174.39,20.3544],[2179.238,20.2938],[2184.086,20.2316],[2188.934,20.1683],[2193.783,20.1041],[2203.479,19.9749],[2208.327,19.9108],[2213.175,19.8474],[2218.023,19.7852],[2222.871,19.7246],[2227.72,19.666],[2232.568,19.6098],[2237.416,19.5564],[2242.264,19.5062],[2247.112,19.4613],[2251.96,19.4231],[2256.808,19.3913],[2261.656,19.3655],[2266.505,19.3453],[2271.353,19.3303],[2276.201,19.32],[2281.049,19.3142],[2285.897,19.3123],[2290.745,19.314],[2295.593,19.3189],[2300.442,19.3267],[2305.29,19.3368],[2310.138,19.3489],[2314.986,19.3626],[2319.834,19.3775],[2324.682,19.3932],[2334.379,19.4254],[2339.227,19.441],[2344.075,19.4559],[2348.923,19.4696],[2353.771,19.4818],[2358.619,19.4919],[2363.467,19.4996],[2368.315,19.5045],[2373.164,19.5062],[2682.963,19.5062],[2688.845,19.4696],[2694.728,19.3654],[2700.61,19.2021],[2706.492,18.9884],[2712.375,18.7328],[2718.257,18.4437],[2724.139,18.1299],[2730.022,17.7997],[2735.904,17.4619],[2741.787,17.1248],[2747.669,16.7971],[2753.551,16.4873],[2759.434,16.204],[2765.316,15.9556],[2771.198,15.7509],[2777.081,15.5982],[2782.963,15.5062],[2784.963,15.4862],[2787.852,15.4601],[2790.74,15.4405],[2793.629,15.4274],[2796.517,15.4205],[2799.406,15.4196],[2802.294,15.4246],[2805.183,15.4352],[2808.071,15.4513],[2810.96,15.4726],[2813.848,15.4989],[2816.737,15.5301],[2819.626,15.5659],[2822.514,15.6062],[2825.403,15.6508],[2828.291,15.6994],[2831.18,15.7519],[2834.068,15.808],[2836.957,15.8677],[2839.845,15.9306],[2842.734,15.9966],[2845.622,16.0654],[2848.511,16.137],[2851.399,16.211],[2854.288,16.2874],[2857.177,16.3658],[2860.065,16.4462],[2862.954,16.5282],[2865.842,16.6118],[2868.731,16.6966],[2871.619,16.7826],[2874.508,16.8695],[2877.396,16.9571],[2880.285,17.0452],[2883.173,17.1337],[2886.062,17.2223],[2888.951,17.3108],[2891.839,17.3991],[2894.728,17.4869],[2897.616,17.5741],[2900.505,17.6604],[2903.393,17.7456],[2906.282,17.8296],[2909.17,17.9122],[2912.059,17.9931],[2914.947,18.0722],[2917.836,18.1493],[2920.724,18.2241],[2923.613,18.2965],[2926.502,18.3663],[2929.39,18.4333],[2932.279,18.4973],[2935.167,18.558],[2940.631,18.6768],[2946.094,18.8127],[2951.558,18.963],[2957.022,19.1251],[2962.485,19.2963],[2967.949,19.4737],[2973.413,19.6548],[2978.876,19.8368],[2984.34,20.0169],[2989.804,20.1926],[2995.267,20.361],[2997.267,20.421],[2999.231,20.4775],[3001.194,20.5296],[3003.158,20.5777],[3005.121,20.6223],[3007.085,20.6638],[3009.048,20.7026],[3011.012,20.7394],[3012.975,20.7744],[3014.939,20.8083],[3016.902,20.8413],[3018.866,20.8741],[3020.829,20.907],[3022.793,20.9405],[3024.756,20.9751],[3026.72,21.0112],[3028.683,21.0493],[3062.099,21.7176],[3067.432,21.8355],[3072.766,21.9731],[3078.099,22.1265],[3083.432,22.2918],[3088.766,22.465],[3099.432,22.8192],[3104.766,22.9924],[3110.099,23.1576],[3114.175,23.3076],[3118.25,23.4601],[3122.326,23.6152],[3126.401,23.7728],[3130.477,23.9329],[3134.553,24.0954],[3138.628,24.2603],[3142.704,24.4274],[3146.78,24.5968],[3150.855,24.7683],[3154.931,24.9421],[3159.006,25.1178],[3163.082,25.2957],[3167.158,25.4754],[3171.233,25.6571],[3175.309,25.8407],[3179.384,26.0261],[3183.46,26.2132],[3187.536,26.402],[3191.611,26.5925],[3195.687,26.7846],[3199.762,26.9782],[3203.838,27.1733],[3207.914,27.3698],[3211.989,27.5677],[3216.065,27.7669],[3220.141,27.9674],[3224.216,28.1691],[3228.292,28.3719],[3232.367,28.5759],[3236.443,28.7809],[3240.519,28.9869],[3244.594,29.1938],[3248.67,29.4016],[3252.745,29.6103],[3256.821,29.8197],[3260.897,30.0299],[3264.972,30.2407],[3269.048,30.4521],[3273.123,30.6641],[3277.199,30.8767],[3281.275,31.0896],[3285.35,31.303],[3289.426,31.5167],[3293.502,31.7307],[3297.577,31.9449],[3301.653,32.1593],[3305.728,32.3738],[3309.804,32.5884],[3313.88,32.8031],[3317.955,33.0177],[3322.031,33.2322],[3326.106,33.4465],[3330.182,33.6607],[3334.258,33.8746],[3338.333,34.0882],[3342.409,34.3014],[3346.484,34.5142],[3350.56,34.7266],[3354.636,34.9384],[3358.711,35.1496],[3362.787,35.3602],[3366.862,35.5702],[3370.938,35.7793],[3375.014,35.9877],[3379.089,36.1953],[3383.165,36.4019],[3387.241,36.6076],[3391.316,36.8122],[3395.392,37.0158],[3399.467,37.2183],[3403.543,37.4196],[3407.619,37.6196],[3411.694,37.8184],[3417.25,38.0283],[3422.805,38.2135],[3428.361,38.374],[3433.916,38.5098],[3439.472,38.6209],[3445.028,38.7073],[3450.583,38.769],[3456.139,38.8061],[3461.694,38.8184],[3467.519,38.774],[3473.344,38.6438],[3479.17,38.4322],[3484.995,38.1434],[3490.82,37.7819],[3496.645,37.352],[3502.47,36.8581],[3508.295,36.3046],[3514.12,35.6957],[3519.946,35.036],[3525.771,34.3297],[3531.596,33.5812],[3537.421,32.7949],[3543.246,31.9752],[3549.071,31.1263],[3554.896,30.2527],[3560.721,29.3588],[3566.547,28.4488],[3572.372,27.5272],[3578.197,26.5984],[3584.022,25.6666],[3589.847,24.7363],[3595.672,23.8117],[3601.497,22.8974],[3607.323,21.9977],[3613.148,21.1168],[3618.973,20.2592],[3624.798,19.4293],[3630.623,18.6313],[3636.448,17.8698],[3642.273,17.1489],[3644.273,16.9089],[3648.263,16.4367],[3652.252,15.9808],[3656.241,15.546],[3660.231,15.1373],[3664.22,14.7596],[3668.209,14.4176],[3672.199,14.1164],[3676.188,13.8379],[3680.177,13.5644],[3684.167,13.3006],[3688.156,13.0515],[3692.145,12.8219],[3696.135,12.6167],[3700.124,12.4409],[3704.033,12.3113],[3707.943,12.2329],[3711.852,12.2022],[3715.762,12.2157],[3719.672,12.2698],[3723.581,12.3611],[3727.491,12.486],[3731.4,12.641],[3735.31,12.8226],[3739.219,13.0273],[3743.129,13.2515],[3747.038,13.4918],[3750.948,13.7445],[3754.857,14.0062],[3758.767,14.2735],[3762.676,14.5426],[3766.586,14.8102],[3770.496,15.0728],[3774.405,15.3267],[3778.315,15.5685],[3782.224,15.8109],[3786.134,16.0689],[3790.043,16.3426],[3793.953,16.6319],[3797.862,16.9368],[3801.772,17.2574],[3805.681,17.5936],[3809.591,17.9455],[3813.5,18.313],[3817.41,18.6961],[3821.32,19.0949],[3825.229,19.5093],[3829.139,19.9394],[3833.048,20.3851],[3836.958,20.8464],[3840.867,21.3233],[3844.777,21.8159],[3848.686,22.3242],[3852.596,22.8481],[3856.505,23.3876],[3860.495,23.9351],[3864.484,24.4623],[3868.473,24.9715],[3872.463,25.4653],[3876.452,25.946],[3880.441,26.4162],[3884.431,26.8782],[3888.42,27.3346],[3892.409,27.7876],[3896.399,28.2399],[3900.388,28.6938],[3904.377,29.1517],[3908.367,29.6162],[3912.356,30.0896],[3918.238,30.7748],[3924.121,31.4184],[3930.003,32.0204],[3935.885,32.581],[3941.768,33.1],[3947.65,33.5775],[3953.532,34.0135],[3959.415,34.408],[3965.297,34.7609],[3971.179,35.0723],[3977.062,35.3422],[3982.944,35.5706],[3988.826,35.7575],[3994.709,35.9028],[4000.591,36.0066],[4006.474,36.0689],[4012.356,36.0896],[4016.283,36.0667],[4020.21,36.0001],[4024.137,35.8935],[4028.064,35.7503],[4031.991,35.5742],[4035.918,35.3686],[4039.845,35.1371],[4043.772,34.8833],[4047.699,34.6105],[4051.626,34.3225],[4055.553,34.0227],[4059.48,33.7146],[4063.407,33.4018],[4067.334,33.0878],[4071.261,32.7762],[4075.188,32.4705],[4079.115,32.1742],[4083.042,31.8909],[4086.969,31.6241],[4090.896,31.3773],[4092.896,31.2573],[4097.896,30.9651],[4102.896,30.6948],[4107.896,30.4557],[4112.896,30.2573],[4118.062,30.0843],[4123.229,29.9243],[4128.396,29.7729],[4138.729,29.4787],[4143.896,29.3273],[4145.896,29.2673],[4147.859,29.212],[4149.823,29.1636],[4151.786,29.1216],[4153.75,29.0856],[4155.713,29.0552],[4157.677,29.0298],[4159.64,29.009],[4161.604,28.9924],[4163.567,28.9794],[4165.531,28.9697],[4167.494,28.9627],[4169.458,28.958],[4171.421,28.9552],[4173.385,28.9537],[4175.348,28.9532],[4177.312,28.9531],[4402.899,28.9531],[4406.757,28.9496],[4410.616,28.9394],[4414.474,28.9224],[4418.333,28.8989],[4422.192,28.8688],[4426.05,28.8324],[4429.909,28.7898],[4433.768,28.741],[4437.626,28.6862],[4441.485,28.6255],[4445.343,28.559],[4449.202,28.4868],[4453.061,28.409],[4456.919,28.3258],[4460.778,28.2372],[4464.636,28.1434],[4468.495,28.0444],[4472.354,27.9405],[4476.212,27.8316],[4480.071,27.718],[4483.929,27.5997],[4487.788,27.4769],[4491.647,27.3496],[4495.505,27.2179],[4499.364,27.0821],[4503.223,26.9422],[4507.081,26.7982],[4510.94,26.6504],[4514.798,26.4988],[4518.657,26.3436],[4522.516,26.1848],[4526.374,26.0226],[4530.233,25.8571],[4534.091,25.6884],[4537.95,25.5166],[4541.809,25.3418],[4545.667,25.1642],[4549.526,24.9838],[4553.384,24.8008],[4557.243,24.6152],[4561.102,24.4273],[4564.96,24.237],[4568.819,24.0446],[4572.678,23.8501],[4576.536,23.6536],[4580.395,23.4553],[4584.253,23.2553],[4588.112,23.0536],[4591.971,22.8504],[4595.829,22.6459],[4599.688,22.44],[4603.546,22.233],[4607.405,22.025],[4611.264,21.816],[4615.122,21.6061],[4618.981,21.3956],[4622.839,21.1844],[4626.698,20.9728],[4630.557,20.7608],[4634.415,20.5485],[4638.274,20.3361],[4642.133,20.1236],[4645.991,19.9112],[4649.85,19.699],[4653.708,19.4871],[4657.567,19.2756],[4661.426,19.0646],[4665.284,18.8543],[4669.143,18.6447],[4673.001,18.436],[4676.86,18.2283],[4680.719,18.0217],[4684.577,17.8163],[4688.436,17.6121],[4692.294,17.4095],[4696.153,17.2083],[4700.012,17.0089],[4703.87,16.8111],[4707.729,16.6153],[4711.588,16.4215],[4715.446,16.2298],[4719.305,16.0403],[4723.163,15.8531],[4727.022,15.6684],[4730.881,15.4862],[4734.739,15.3068],[4738.598,15.1301],[4742.456,14.9563],[4746.315,14.7855],[4750.174,14.6178],[4754.032,14.4534],[4757.891,14.2923],[4799.779,12.6168],[4805.661,12.3882],[4811.544,12.1723],[4817.426,11.9677],[4823.308,11.7733],[4829.191,11.5879],[4835.073,11.4102],[4840.955,11.239],[4846.838,11.0732],[4852.72,10.9113],[4858.602,10.7524],[4864.485,10.595],[4870.367,10.4381],[4876.249,10.2804],[4882.132,10.1206],[4888.014,9.9575],[4893.896,9.79],[4899.779,9.6168],[5161.548,1.7637],[5167.103,1.5716],[5172.659,1.3395],[5178.214,1.0843],[5183.77,0.8225],[5189.325,0.5709],[5194.881,0.3462],[5200.437,0.165],[5205.992,0.044],[5211.548,0.0],[5380.548,0.0]]},
"road/e-track-3": {"copyright":"(C) 1999 by Eric Espie","len":4208.356,"segs":[[400.0,0.0],[41.888,0.0333333],[40.0,0.0],[26.18,-0.0333333],[200.0,-0.00349066],[31.416,-0.0166667],[100.0,-0.00349066],[57.596,-0.0166667],[100.0,-0.00349066],[41.888,-0.0166667],[250.0,0.0],[41.888,0.0125],[27.925,0.025],[35.081,-0.0333333],[250.0,0.0],[188.496,0.0025],[300.0,0.0],[226.893,-0.005],[235.619,-0.00666667],[78.54,-0.01],[115.192,-0.0166667],[62.832,0.0222222],[181.514,0.00769231],[104.72,0.01],[279.253,0.005],[36.652,-0.0142857],[20.944,-0.0333333],[10.472,-0.05],[52.36,-0.0166667],[50.0,0.0],[97.738,-0.0142857],[140.0,0.0],[36.652,0.0333333],[43.423,0.0],[23.562,-0.0333333],[279.633,0.0]],"turn":-6.28318,"width":12.0,"z":[[0.0,0.0],[1.0,0.0],[6.8,0.0104],[12.6,0.0352],[18.4,0.0648],[24.2,0.0896],[30.0,0.1],[35.455,0.0953],[40.909,0.0826],[46.364,0.0635],[51.818,0.0399],[57.273,0.0136],[62.727,-0.0136],[68.182,-0.0399],[73.636,-0.0635],[79.091,-0.0826],[84.545,-0.0953],[90.0,-0.1],[95.0,-0.0852],[100.0,-0.0481],[110.0,0.0481],[115.0,0.0852],[120.0,0.1],[125.455,0.0977],[130.909,0.0913],[136.364,0.0817],[141.818,0.0699],[147.273,0.0568],[152.727,0.0432],[158.182,0.0301],[163.636,0.0183],[169.091,0.0087],[174.545,0.0023],[180.0,0.0],[181.0,0.0],[185.8,0.0052],[190.6,0.0176],[195.4,0.0324],[200.2,0.0448],[205.0,0.05],[210.625,0.0466],[216.25,0.0375],[221.875,0.0247],[233.125,-0.0047],[238.75,-0.0175],[244.375,-0.0266],[250.0,-0.03],[255.714,-0.0281],[261.429,-0.0228],[267.143,-0.0147],[272.857,-0.0042],[278.571,0.0079],[284.286,0.0212],[295.714,0.0488],[301.429,0.0621],[307.143,0.0742],[312.857,0.0847],[318.571,0.0928],[324.286,0.0981],[330.0,0.1],[335.833,0.098],[341.667,0.0926],[347.5,0.0844],[353.333,0.0741],[359.167,0.0624],[370.833,0.0376],[376.667,0.0259],[382.5,0.0156],[388.333,0.0074],[394.167,0.002],[400.0,0.0],[441.888,0.0],[447.721,0.0356],[453.555,0.1296],[459.388,0.2625],[471.055,0.5671],[476.888,0.7],[508.068,1.3236],[513.95,1.3774],[519.833,1.3114],[525.715,1.1371],[531.597,0.866],[537.48,0.5099],[543.362,0.0804],[549.244,-0.4111],[555.127,-0.9528],[561.009,-1.5332],[566.891,-2.1407],[572.774,-2.7636],[578.656,-3.3904],[584.538,-4.0095],[590.421,-4.6092],[596.303,-5.178],[602.186,-5.7043],[608.068,-6.1764],[613.95,-6.637],[619.833,-7.1312],[625.715,-7.6511],[631.597,-8.1886],[637.48,-8.7359],[643.362,-9.2851],[649.244,-9.8281],[655.127,-10.3572],[661.009,-10.8642],[666.891,-11.3413],[672.774,-11.7805],[678.656,-12.174],[684.538,-12.5137],[690.421,-12.7917],[696.303,-13.0001],[702.186,-13.131],[708.068,-13.1764],[739.484,-13.1764],[745.366,-13.1365],[751.249,-13.0233],[757.131,-12.8467],[763.013,-12.6163],[768.896,-12.3419],[774.778,-12.0333],[780.66,-11.7003],[786.543,-11.3527],[792.425,-11.0001],[798.307,-10.6525],[804.19,-10.3195],[810.072,-10.0109],[815.954,-9.7366],[821.837,-9.5061],[827.719,-9.3295],[833.602,-9.2163],[839.484,-9.1764],[897.08,-9.1764],[902.962,-9.2436],[908.844,-9.4369],[914.727,-9.7443],[920.609,-10.1534],[926.492,-10.6521],[932.374,-11.2281],[938.256,-11.8693],[944.139,-12.5633],[950.021,-13.2981],[955.903,-14.0614],[961.786,-14.841],[967.668,-15.6246],[973.55,-16.4001],[979.433,-17.1552],[985.315,-17.8778],[991.197,-18.5556],[997.08,-19.1764],[1038.968,-23.3652],[1044.85,-23.9762],[1050.732,-24.6272],[1056.615,-25.3094],[1062.497,-26.0145],[1068.379,-26.7338],[1074.262,-27.4588],[1080.144,-28.181],[1086.027,-28.8918],[1091.909,-29.5826],[1097.791,-30.2449],[1103.674,-30.8702],[1109.556,-31.4499],[1115.438,-31.9754],[1121.321,-32.4383],[1127.203,-32.8299],[1133.085,-33.1417],[1138.968,-33.3652],[1144.523,-33.5483],[1150.079,-33.7561],[1161.19,-34.1965],[1166.745,-34.4043],[1172.301,-34.5874],[1177.857,-34.7335],[1183.412,-34.8302],[1188.968,-34.8652],[1194.85,-34.8153],[1200.732,-34.6739],[1206.615,-34.453],[1212.497,-34.165],[1218.379,-33.822],[1224.262,-33.4363],[1230.144,-33.0201],[1236.027,-32.5855],[1241.909,-32.1449],[1247.791,-31.7103],[1253.674,-31.2941],[1259.556,-30.9083],[1265.438,-30.5654],[1271.321,-30.2774],[1277.203,-30.0565],[1283.085,-29.9151],[1288.968,-29.8652],[1393.862,-29.8652],[1399.418,-29.8635],[1404.973,-29.8589],[1410.529,-29.8522],[1416.084,-29.8443],[1421.64,-29.836],[1427.195,-29.8282],[1432.751,-29.8215],[1438.306,-29.8169],[1443.862,-29.8152],[1449.306,-29.7752],[1454.751,-29.6646],[1460.195,-29.4976],[1465.64,-29.2882],[1471.084,-29.0506],[1481.973,-28.5472],[1487.418,-28.3096],[1492.862,-28.1002],[1493.862,-28.0652],[1499.418,-27.8591],[1504.973,-27.6324],[1510.529,-27.3893],[1516.084,-27.1338],[1521.64,-26.8701],[1532.751,-26.3344],[1538.306,-26.0707],[1543.862,-25.8152],[1549.418,-25.5734],[1554.973,-25.3459],[1560.529,-25.13],[1566.084,-24.9227],[1571.64,-24.7212],[1582.751,-24.324],[1588.306,-24.1225],[1593.862,-23.9152],[1599.418,-23.7006],[1604.973,-23.4798],[1610.529,-23.2541],[1616.084,-23.0247],[1621.64,-22.7928],[1632.751,-22.3265],[1638.306,-22.0946],[1643.862,-21.8652],[1649.752,-21.6459],[1655.643,-21.469],[1661.533,-21.3317],[1667.424,-21.2312],[1673.314,-21.1647],[1679.205,-21.1293],[1685.095,-21.1223],[1690.986,-21.1407],[1696.876,-21.1817],[1702.767,-21.2426],[1708.657,-21.3204],[1714.548,-21.4124],[1720.438,-21.5157],[1726.329,-21.6275],[1732.219,-21.7449],[1744.0,-21.9855],[1749.891,-22.1029],[1755.781,-22.2147],[1761.672,-22.318],[1767.562,-22.41],[1773.453,-22.4878],[1779.343,-22.5487],[1785.234,-22.5897],[1791.124,-22.6081],[1797.015,-22.601],[1802.905,-22.5657],[1808.796,-22.4992],[1814.686,-22.3987],[1820.577,-22.2614],[1826.467,-22.0845],[1832.358,-21.8652],[1838.24,-21.6717],[1844.122,-21.5678],[1850.005,-21.5449],[1855.887,-21.5942],[1861.769,-21.707],[1867.652,-21.8748],[1873.534,-22.0889],[1879.416,-22.3405],[1885.299,-22.621],[1891.181,-22.9218],[1897.063,-23.2341],[1902.946,-23.5493],[1908.828,-23.8587],[1914.71,-24.1537],[1920.593,-24.4255],[1926.475,-24.6656],[1932.358,-24.8652],[1937.913,-25.026],[1943.469,-25.1766],[1949.024,-25.3189],[1954.58,-25.455],[1960.135,-25.5871],[1971.246,-25.847],[1976.802,-25.9791],[1982.358,-26.1152],[1987.913,-26.2657],[1993.469,-26.4369],[1999.024,-26.6245],[2004.58,-26.8244],[2010.135,-27.0326],[2021.246,-27.4571],[2026.802,-27.6653],[2032.358,-27.8652],[2038.24,-28.0675],[2044.122,-28.2623],[2050.005,-28.449],[2055.887,-28.6269],[2061.769,-28.7954],[2067.652,-28.9539],[2073.534,-29.1019],[2079.416,-29.2387],[2085.299,-29.3637],[2091.181,-29.4762],[2097.063,-29.5758],[2102.946,-29.6617],[2108.828,-29.7333],[2114.71,-29.7901],[2120.593,-29.8314],[2126.475,-29.8567],[2132.358,-29.8652],[2135.848,-29.8652],[2141.666,-29.8474],[2147.484,-29.8006],[2153.301,-29.7343],[2164.937,-29.5824],[2170.755,-29.5161],[2174.245,-29.4812],[2179.957,-29.4043],[2185.669,-29.2915],[2191.381,-29.1484],[2197.093,-28.9808],[2202.805,-28.7944],[2208.517,-28.5947],[2214.229,-28.3875],[2219.941,-28.1783],[2225.653,-27.973],[2231.365,-27.7771],[2237.077,-27.5963],[2242.895,-27.4271],[2248.713,-27.2683],[2254.531,-27.119],[2260.348,-26.9783],[2266.166,-26.8456],[2271.984,-26.72],[2277.802,-26.6008],[2283.619,-26.4871],[2289.437,-26.3781],[2295.255,-26.2731],[2301.073,-26.1712],[2306.89,-26.0718],[2312.708,-25.9739],[2324.344,-25.7797],[2330.162,-25.6818],[2335.979,-25.5823],[2341.797,-25.4805],[2347.615,-25.3755],[2353.433,-25.2665],[2359.25,-25.1528],[2365.141,-25.0306],[2371.031,-24.9],[2376.922,-24.7611],[2382.812,-24.6144],[2388.703,-24.4602],[2394.593,-24.2988],[2400.484,-24.1306],[2406.374,-23.9559],[2412.265,-23.7749],[2418.155,-23.5881],[2424.046,-23.3958],[2429.936,-23.1983],[2435.827,-22.996],[2441.717,-22.7891],[2447.608,-22.578],[2453.498,-22.3631],[2459.389,-22.1446],[2465.279,-21.9229],[2471.17,-21.6984],[2477.06,-21.4713],[2482.951,-21.242],[2488.841,-21.0108],[2494.732,-20.778],[2500.622,-20.5441],[2506.512,-20.3093],[2512.403,-20.0739],[2518.293,-19.8383],[2524.184,-19.6028],[2530.074,-19.3677],[2535.965,-19.1335],[2541.855,-18.9003],[2547.746,-18.6686],[2553.636,-18.4386],[2559.527,-18.2107],[2565.417,-17.9853],[2571.308,-17.7626],[2577.198,-17.543],[2583.089,-17.3269],[2588.979,-17.1144],[2594.87,-16.9061],[2600.48,-16.7214],[2606.09,-16.5581],[2611.7,-16.4137],[2617.31,-16.2856],[2622.92,-16.1712],[2628.53,-16.0681],[2634.14,-15.9735],[2639.75,-15.8849],[2645.36,-15.7997],[2650.97,-15.7154],[2656.58,-15.6294],[2662.19,-15.5391],[2667.8,-15.442],[2673.41,-15.3353],[2677.382,-15.2532],[2681.354,-15.1659],[2685.326,-15.0736],[2689.298,-14.9768],[2693.27,-14.8755],[2697.242,-14.7703],[2701.214,-14.6612],[2705.187,-14.5487],[2709.159,-14.4329],[2713.131,-14.3142],[2717.103,-14.1929],[2721.075,-14.0692],[2725.047,-13.9434],[2729.019,-13.8158],[2732.992,-13.6867],[2736.964,-13.5564],[2740.936,-13.4252],[2744.908,-13.2933],[2748.88,-13.161],[2752.852,-13.0286],[2756.824,-12.8964],[2760.796,-12.7646],[2764.769,-12.6337],[2768.741,-12.5037],[2772.713,-12.3751],[2776.685,-12.2481],[2780.657,-12.123],[2784.629,-12.0001],[2788.601,-11.8796],[3416.92,6.97],[3422.156,7.0854],[3427.392,7.1303],[3432.628,7.1238],[3437.864,7.0854],[3443.1,7.0341],[3448.336,6.9892],[3453.572,6.97],[3457.761,6.9489],[3461.949,6.8949],[3466.138,6.8222],[3470.327,6.7448],[3474.516,6.6768],[3928.723,0.3179],[3934.526,0.2433],[3940.329,0.1815],[3946.131,0.1311],[3951.934,0.091],[3957.737,0.0601],[3963.54,0.0371],[3969.343,0.0208],[3975.145,0.0102],[3980.948,0.004],[3986.751,0.001],[3992.554,0.0],[3998.356,0.0],[4003.811,0.003],[4009.265,0.0113],[4014.72,0.0237],[4020.175,0.0391],[4025.629,0.0562],[4031.084,0.0738],[4036.538,0.0909],[4041.993,0.1063],[4047.447,0.1187],[4052.902,0.127],[4058.356,0.13],[4064.156,0.1186],[4069.956,0.0913],[4075.756,0.0587],[4081.556,0.0314],[4087.356,0.02],[4088.356,0.02],[4093.811,0.016],[4099.265,0.0052],[4104.72,-0.011],[4110.175,-0.0311],[4115.629,-0.0534],[4121.084,-0.0766],[4126.538,-0.0989],[4131.993,-0.119],[4137.447,-0.1352],[4142.902,-0.146],[4148.356,-0.15],[4153.811,-0.1465],[4159.265,-0.1369],[4164.72,-0.1226],[4170.175,-0.1049],[4175.629,-0.0852],[4181.084,-0.0648],[4186.538,-0.0451],[4191.993,-0.0274],[4197.447,-0.0131],[4202.902,-0.0035],[4208.356,0.0]]},
"road/e-track-4": {"copyright":"(C) 2000 by Eric Espie","len":7041.68,"segs":[[500.0,0.0],[167.552,0.00833333],[95.993,0.00909091],[72.606,-0.0125],[198.968,-0.00333333],[126.711,-0.00909091],[103.847,0.00285714],[127.235,-0.0037037],[108.909,-0.00625],[141.372,-0.00555556],[182.387,0.00909091],[87.965,-0.00833333],[195.477,-0.00625],[600.0,0.0],[458.673,-0.00136986],[530.0,0.0],[209.44,0.000666667],[421.497,-0.00144928],[171.042,-0.00204082],[112.399,-0.0142857],[240.0,0.0],[73.304,0.01],[27.275,0.0],[67.544,0.0111111],[226.893,-0.00192308],[250.0,0.0],[326.726,-0.00416667],[291.819,-0.00113636],[120.428,-0.01],[117.286,-0.00416667],[70.0,0.0],[89.535,0.00526316],[164.759,0.00625],[364.042,0.0]],"turn":-6.28319,"width":15.0,"z":[[0.0,0.0],[667.552,0.0],[677.151,-0.0182],[686.75,-0.0691],[696.35,-0.1469],[705.949,-0.2457],[715.548,-0.36],[725.147,-0.4838],[734.747,-0.6115],[744.346,-0.7372],[753.945,-0.8553],[763.545,-0.9599],[772.853,-1.2082],[791.47,-2.0769],[1161.829,-16.8913],[1171.269,-17.2034],[1180.71,-17.3969],[1190.151,-17.4905],[1199.591,-17.503],[1209.032,-17.4531],[1218.473,-17.3594],[1227.913,-17.2408],[1237.354,-17.116],[1246.795,-17.0036],[1256.235,-16.9225],[1265.676,-16.8913],[1275.463,-16.8479],[1285.25,-16.7245],[1295.038,-16.5317],[1304.825,-16.2797],[1314.612,-15.9792],[1324.4,-15.6404],[1334.187,-15.2738],[1343.974,-14.8898],[1353.761,-14.4989],[1363.549,-14.1115],[1373.336,-13.7379],[1383.123,-13.3887],[1392.91,-13.0743],[1402.811,-12.7273],[1412.712,-12.2969],[1422.613,-11.8076],[1432.514,-11.2839],[1442.414,-10.7504],[1452.315,-10.2317],[1462.216,-9.7522],[1472.117,-9.3365],[1482.017,-9.0092],[1491.918,-8.7948],[1501.819,-8.7179],[1643.191,-8.7179],[1652.79,-8.5919],[1662.389,-8.286],[1671.989,-7.908],[1681.588,-7.566],[1691.187,-7.3613],[1700.787,-7.3074],[1710.386,-7.3804],[1719.985,-7.5565],[1729.584,-7.8119],[1739.184,-8.1229],[1748.783,-8.4656],[1758.382,-8.8163],[1767.982,-9.1511],[1777.581,-9.4462],[1787.18,-9.6779],[1796.78,-9.9658],[1806.379,-10.3498],[1815.978,-10.6858],[1825.578,-10.8298],[1867.465,-10.8298],[1876.681,-10.7966],[1885.896,-10.7118],[1895.111,-10.5975],[1904.327,-10.4759],[1913.542,-10.369],[1923.515,-10.2423],[1933.489,-10.0678],[1943.462,-9.8546],[1953.435,-9.6118],[1963.409,-9.3488],[1973.382,-9.0745],[1983.355,-8.7982],[1993.329,-8.529],[2003.302,-8.2761],[2013.275,-8.0487],[2023.249,-7.8558],[2033.222,-7.7067],[2043.195,-7.6106],[2053.169,-7.5765],[2109.019,-7.5765],[2118.11,-7.6929],[2127.201,-8.0122],[2136.292,-8.4893],[2145.383,-9.0791],[2154.474,-9.7365],[2163.564,-10.4164],[2172.655,-11.0738],[2181.746,-11.6636],[2190.837,-12.1407],[2199.928,-12.46],[2209.019,-12.5765],[2218.11,-12.466],[2227.201,-12.1557],[2236.292,-11.6772],[2245.383,-11.0618],[2254.474,-10.3413],[2263.564,-9.5472],[2272.655,-8.711],[2281.746,-7.8642],[2290.837,-7.0385],[2299.928,-6.2654],[2309.019,-5.5765],[2317.352,-4.9862],[2325.686,-4.4098],[2334.019,-3.889],[2342.352,-3.4654],[2350.686,-3.1806],[2359.019,-3.0765],[2368.394,-3.1332],[2377.769,-3.2962],[2387.144,-3.5544],[2396.519,-3.8968],[2405.894,-4.3124],[2415.269,-4.7903],[2424.644,-5.3195],[2434.019,-5.889],[2443.394,-6.4877],[2452.769,-7.1048],[2462.144,-7.7292],[2471.519,-8.3499],[2480.894,-8.956],[2490.269,-9.5364],[2499.644,-10.0803],[2509.019,-10.5765],[2518.543,-11.0792],[2528.067,-11.6325],[2537.59,-12.2325],[2547.114,-12.8751],[2556.638,-13.5567],[2566.162,-14.2733],[2575.686,-15.0209],[2585.21,-15.7958],[2594.733,-16.594],[2604.257,-17.4116],[2613.781,-18.2448],[2623.305,-19.0896],[2632.829,-19.9422],[2651.876,-21.6552],[2661.4,-22.5078],[2670.924,-23.3526],[2680.448,-24.1858],[2689.971,-25.0034],[2699.495,-25.8016],[2709.019,-26.5765],[2718.99,-27.3356],[2728.961,-28.0192],[2738.932,-28.6298],[2748.904,-29.1701],[2758.875,-29.6425],[2768.846,-30.0496],[2778.817,-30.3939],[2788.788,-30.678],[2798.759,-30.9044],[2808.73,-31.0757],[2818.702,-31.1944],[2828.673,-31.2631],[2838.644,-31.2843],[2848.615,-31.2605],[2858.586,-31.1943],[2868.557,-31.0882],[2878.528,-30.9448],[2888.5,-30.7666],[2898.471,-30.5562],[2908.442,-30.3161],[2918.413,-30.0489],[2928.384,-29.7571],[2938.355,-29.4432],[2948.326,-29.1098],[2958.298,-28.7594],[2968.269,-28.3947],[2978.24,-28.018],[2988.211,-27.632],[2998.182,-27.2393],[3008.153,-26.8422],[3018.124,-26.4435],[3028.096,-26.0457],[3038.067,-25.6512],[3048.038,-25.2627],[3058.009,-24.8827],[3067.98,-24.5136],[3077.951,-24.1582],[3087.922,-23.8189],[3097.894,-23.4982],[3107.865,-23.1987],[3117.836,-22.923],[3127.807,-22.6736],[3137.778,-22.453],[3147.749,-22.2638],[3157.72,-22.1085],[3167.692,-21.9897],[3176.025,-21.8046],[3184.358,-21.4527],[3192.692,-20.9897],[3209.358,-19.9527],[3217.692,-19.4897],[3227.067,-19.0272],[3236.442,-18.5786],[3245.817,-18.1461],[3255.192,-17.7319],[3264.567,-17.3383],[3273.942,-16.9673],[3283.317,-16.6212],[3292.692,-16.3022],[3302.067,-16.0126],[3311.442,-15.7544],[3320.817,-15.5299],[3330.192,-15.3413],[3339.567,-15.1908],[3348.942,-15.0806],[3358.317,-15.0128],[3367.692,-14.9897],[3467.692,-14.9897],[3476.782,-14.8966],[3485.873,-14.6411],[3494.964,-14.2595],[3504.055,-13.7876],[3513.146,-13.2617],[3522.237,-12.7178],[3531.328,-12.1919],[3540.419,-11.72],[3549.51,-11.3384],[3558.601,-11.0829],[3567.692,-10.9897],[3576.977,-11.0665],[3586.263,-11.2854],[3595.549,-11.6293],[3604.834,-12.0813],[3614.12,-12.6242],[3623.406,-13.2411],[3632.692,-13.9147],[3641.977,-14.6282],[3651.263,-15.3645],[3660.549,-16.1064],[3669.834,-16.8369],[3679.12,-17.539],[3688.406,-18.1957],[3697.692,-18.7897],[3707.665,-19.3325],[3717.638,-19.7694],[3727.611,-20.1087],[3737.585,-20.3583],[3747.558,-20.5266],[3757.531,-20.6216],[3767.505,-20.6514],[3777.478,-20.6243],[3787.451,-20.5483],[3797.425,-20.4316],[3807.398,-20.2824],[3817.371,-20.1087],[3827.345,-19.9187],[3847.291,-19.5225],[3857.265,-19.3325],[3867.238,-19.1588],[3877.211,-19.0096],[3887.184,-18.8929],[3897.158,-18.8169],[3907.131,-18.7897],[3916.933,-18.7627],[3926.736,-18.6829],[3936.538,-18.5521],[3946.34,-18.3724],[3956.142,-18.1456],[3965.945,-17.8737],[3975.747,-17.5584],[3985.549,-17.2019],[3995.351,-16.8059],[4005.154,-16.3723],[4014.956,-15.9031],[4024.758,-15.4003],[4034.56,-14.8656],[4044.363,-14.301],[4054.165,-13.7084],[4063.967,-13.0897],[4073.769,-12.4469],[4083.572,-11.7817],[4093.374,-11.0963],[4103.176,-10.3924],[4112.978,-9.6719],[4122.781,-8.9368],[4132.583,-8.189],[4142.385,-7.4304],[4152.187,-6.6628],[4161.99,-5.8883],[4171.792,-5.1087],[4181.594,-4.3259],[4191.397,-3.5418],[4201.199,-2.7584],[4211.001,-1.9775],[4220.803,-1.201],[4230.606,-0.431],[4240.408,0.3309],[4250.21,1.0825],[4260.012,1.822],[4269.815,2.5476],[4279.617,3.2572],[4289.419,3.949],[4299.221,4.6212],[4309.024,5.2716],[4318.826,5.8986],[4328.628,6.5001],[4612.07,23.5066],[4621.16,23.9806],[4630.251,24.324],[4639.342,24.5546],[4648.433,24.6906],[4657.524,24.75],[4666.615,24.7507],[4675.706,24.7109],[4684.797,24.6486],[4693.888,24.5817],[4702.979,24.5283],[4712.07,24.5066],[4721.403,24.4352],[4730.736,24.2344],[4740.07,23.9242],[4749.403,23.5243],[4758.736,23.0547],[4768.07,22.5354],[4777.403,21.9861],[4786.736,21.427],[4796.07,20.8778],[4805.403,20.3584],[4814.736,19.8888],[4824.07,19.489],[4833.403,19.1787],[4842.736,18.9779],[4852.07,18.9066],[5020.193,18.9066],[5030.058,18.8245],[5039.922,18.588],[5049.787,18.2119],[5059.652,17.7108],[5069.517,17.0994],[5079.382,16.3925],[5089.247,15.6047],[5099.112,14.7508],[5108.977,13.8454],[5118.842,12.9033],[5128.707,11.9391],[5138.572,10.9675],[5148.436,10.0033],[5158.301,9.0611],[5168.166,8.1558],[5178.031,7.3018],[5187.896,6.514],[5197.761,5.8071],[5207.626,5.1958],[5217.491,4.6947],[5227.356,4.3185],[5237.221,4.0821],[5247.085,4.0],[5256.701,3.9827],[5266.316,3.9326],[5275.932,3.8525],[5285.547,3.7451],[5295.162,3.6131],[5304.778,3.4593],[5314.393,3.2863],[5324.009,3.097],[5333.624,2.8939],[5343.239,2.68],[5352.855,2.4579],[5362.47,2.2303],[5381.701,1.7697],[5391.316,1.5421],[5400.932,1.32],[5410.547,1.1061],[5420.162,0.903],[5429.778,0.7137],[5439.393,0.5407],[5449.009,0.3869],[5458.624,0.2549],[5468.239,0.1475],[5477.855,0.0674],[5487.47,0.0173],[5497.085,0.0],[5506.986,0.0054],[5516.887,0.0211],[5526.788,0.0466],[5536.689,0.081],[5546.589,0.1238],[5556.49,0.1743],[5566.391,0.2318],[5576.292,0.2956],[5586.192,0.3651],[5596.093,0.4397],[5605.994,0.5185],[5615.895,0.6011],[5625.796,0.6866],[5635.696,0.7745],[5645.597,0.864],[5655.498,0.9546],[5665.399,1.0454],[5675.299,1.136],[5685.2,1.2255],[5695.101,1.3134],[5705.002,1.3989],[5714.903,1.4815],[5724.803,1.5603],[5734.704,1.6349],[5744.605,1.7044],[5754.506,1.7682],[5764.406,1.8257],[5774.307,1.8762],[5784.208,1.919],[5794.109,1.9534],[5804.01,1.9789],[5813.91,1.9946],[5823.811,2.0],[5833.585,1.988],[5843.359,1.9534],[5853.133,1.8986],[5862.906,1.8257],[5872.68,1.737],[5882.454,1.6349],[5892.228,1.5214],[5902.002,1.3989],[5911.776,1.2697],[5921.55,1.136],[5941.097,0.864],[5950.871,0.7303],[5960.645,0.6011],[5970.419,0.4786],[5980.193,0.3651],[5989.966,0.263],[5999.74,0.1743],[6009.514,0.1014],[6019.288,0.0466],[6029.062,0.012],[6038.836,0.0],[6236.058,0.0],[6245.832,0.0197],[6255.606,0.0741],[6265.379,0.1562],[6275.153,0.2593],[6284.927,0.3762],[6304.475,0.6238],[6314.249,0.7407],[6324.022,0.8438],[6333.796,0.9259],[6343.57,0.9803],[6353.344,1.0],[6362.094,0.957],[6370.844,0.8438],[6379.594,0.6836],[6397.094,0.3164],[6405.844,0.1562],[6414.594,0.043],[6423.344,0.0],[7041.68,0.0]]},
"road/e-track-6": {"copyright":"(C) 2000-2013 by Eric Espie, Bernhard Wymann","len":4441.279,"segs":[[233.333,0.0],[32.579,-0.015],[133.333,0.0],[72.14,-0.015],[61.222,0.0],[70.977,0.015],[166.667,0.0],[102.393,-0.01875],[133.333,0.0],[55.851,-0.0075],[266.667,0.0],[59.341,-0.005],[150.0,0.0],[62.832,-0.025],[33.333,0.0],[32.579,-0.01875],[33.333,0.0],[62.715,0.0214286],[33.333,0.0],[33.743,0.03],[100.0,0.0],[104.72,0.0075],[166.667,0.0],[97.738,-0.005],[133.333,0.0],[94.248,-0.005],[200.0,0.0],[78.54,-0.03],[133.333,0.0],[32.579,-0.015],[100.0,0.0],[40.724,0.015],[66.667,0.0],[279.253,0.005],[100.0,0.0],[51.196,-0.0075],[66.667,0.0],[62.366,-0.01875],[33.333,0.0],[50.265,-0.025],[33.333,0.0],[33.743,0.015],[33.333,0.0],[31.416,-0.025],[31.416,0.025],[456.701,0.0]],"turn":-6.28319,"width":13.0,"z":[[0.0,0.0],[150.0,0.0],[159.259,0.0777],[168.519,0.2926],[177.778,0.6173],[187.037,1.0242],[196.296,1.4861],[214.815,2.4646],[224.074,2.9264],[233.333,3.3333],[241.478,3.5879],[249.623,3.7406],[257.768,3.8526],[265.913,3.9849],[275.437,4.2148],[284.96,4.5175],[294.484,4.8843],[304.008,5.3066],[313.532,5.7755],[323.056,6.2823],[332.579,6.8183],[342.103,7.3746],[351.627,7.9426],[361.151,8.5136],[370.675,9.0787],[380.199,9.6292],[389.722,10.1564],[399.246,10.6516],[471.386,14.2586],[480.132,14.6495],[488.878,14.9619],[497.624,15.2171],[506.37,15.4366],[515.116,15.6419],[523.862,15.8543],[532.608,16.0953],[541.48,16.403],[550.352,16.7828],[559.224,17.2181],[568.097,17.6922],[576.969,18.1885],[585.841,18.6903],[594.713,19.1811],[603.585,19.6441],[872.644,33.0971],[881.216,33.5449],[889.787,34.0102],[898.359,34.4615],[906.93,34.8673],[915.501,35.1962],[924.073,35.4166],[932.644,35.4971],[941.811,35.3896],[950.978,35.096],[960.144,34.6592],[969.311,34.1221],[978.478,33.5277],[987.644,32.9189],[996.811,32.3389],[1005.978,31.8304],[1387.836,12.7375],[1397.211,12.2801],[1406.586,11.8439],[1415.961,11.4268],[1425.336,11.0265],[1434.711,10.6409],[1444.086,10.2677],[1453.461,9.9048],[1462.836,9.55],[1472.211,9.201],[1481.586,8.8556],[1490.961,8.5118],[1500.336,8.1672],[1509.711,7.8196],[1519.086,7.467],[1528.461,7.107],[1537.836,6.7375],[1666.581,1.5877],[1674.914,1.3273],[1683.247,1.171],[1691.581,1.0564],[1699.914,0.921],[1829.706,-1.6748],[1838.039,-1.8276],[1846.372,-1.9526],[1854.706,-2.0498],[1863.039,-2.1193],[1871.372,-2.1609],[1879.706,-2.1748],[1888.039,-2.0475],[1896.372,-1.7119],[1904.706,-1.2373],[1921.372,-0.1494],[1929.706,0.3252],[2034.426,5.5612],[2044.229,6.0626],[2054.033,6.585],[2063.837,7.1264],[2073.641,7.6848],[2083.445,8.2581],[2093.249,8.8443],[2103.053,9.4414],[2112.857,10.0472],[2122.661,10.6599],[2132.465,11.2773],[2142.269,11.8974],[2152.073,12.5182],[2161.877,13.1377],[2171.68,13.7537],[2181.484,14.3643],[2191.288,14.9675],[2201.092,15.5612],[2526.412,35.0803],[2534.745,35.5549],[2543.078,35.9877],[2551.412,36.3928],[2568.078,37.1752],[2576.412,37.5803],[2585.787,38.0037],[2595.162,38.3421],[2604.537,38.6043],[2613.912,38.7991],[2623.287,38.9353],[2632.662,39.0217],[2642.037,39.0672],[2651.412,39.0803],[2660.787,39.0701],[2670.162,39.0452],[2679.537,39.0144],[2688.912,38.9866],[2698.287,38.9705],[2707.662,38.9749],[2717.037,39.0086],[2726.412,39.0803],[2804.952,39.8657],[2814.475,39.8691],[2823.999,39.7025],[2833.523,39.3861],[2843.047,38.9406],[2852.571,38.3861],[2862.094,37.7433],[2871.618,37.0324],[2881.142,36.2739],[2890.666,35.4882],[2900.19,34.6957],[2909.713,33.9168],[2919.237,33.1719],[2928.761,32.4814],[2938.285,31.8657],[3737.738,-16.1014],[3746.071,-16.4556],[3754.404,-16.6014],[3762.738,-16.6639],[3771.071,-16.7681],[3821.336,-17.7734],[3829.67,-17.8671],[3838.003,-17.8567],[3846.336,-17.8046],[3854.67,-17.7734],[3984.578,-17.7734],[3994.102,-17.6563],[4003.626,-17.3205],[4013.149,-16.7889],[4022.673,-16.0845],[4032.197,-15.2305],[4041.721,-14.2498],[4051.245,-13.1655],[4060.768,-12.0005],[4070.292,-10.778],[4079.816,-9.521],[4089.34,-8.2524],[4098.864,-6.9954],[4108.387,-5.7728],[4117.911,-4.6079],[4127.435,-3.5236],[4136.959,-2.5429],[4146.483,-1.6889],[4156.006,-0.9845],[4165.53,-0.4529],[4175.054,-0.1171],[4184.578,0.0],[4441.279,0.0]]},
"road/eroad": {"copyright":"(C) 1999-2005 by Eric Espie, Bernhard Wymann","len":3260.426,"segs":[[205.0,0.0],[29.671,-0.01],[50.0,0.0],[62.832,0.01],[132.645,-0.0025],[161.268,0.0142857],[43.982,-0.0166667],[39.095,0.0142857],[36.652,-0.0166667],[33.51,0.0166667],[157.08,0.00833333],[191.986,-0.01],[209.44,0.00666667],[41.888,-0.0125],[235.619,0.00666667],[50.0,0.0],[78.54,0.02],[55.851,-0.025],[8.727,0.02],[76.794,-0.025],[34.907,0.01],[66.323,0.025],[25.133,-0.0125],[36.652,0.0142857],[90.757,-0.025],[11.17,0.025],[125.664,0.0111111],[46.077,0.025],[56.549,-0.0166667],[57.596,0.02],[39.794,-0.025],[90.0,0.0],[78.54,0.02],[32.812,-0.025],[192.999,0.0103093],[97.01,-0.00809608],[277.866,0.0]],"turn":6.28319,"width":16.0,"z":[[0.0,0.0],[234.671,0.0],[251.337,-0.0926],[284.671,-0.5],[291.652,-0.5991],[298.633,-0.7499],[305.615,-0.9422],[312.596,-1.1654],[319.577,-1.4093],[333.54,-1.9178],[340.521,-2.1617],[347.502,-2.385],[354.484,-2.623],[361.465,-2.9152],[368.446,-3.2569],[375.428,-3.6435],[382.409,-4.0703],[389.39,-4.5327],[396.372,-5.0261],[403.353,-5.5457],[410.334,-6.087],[417.316,-6.6453],[424.297,-7.216],[431.278,-7.7944],[438.26,-8.3759],[445.241,-8.9559],[452.222,-9.5297],[459.204,-10.0926],[466.185,-10.6401],[473.166,-11.1675],[480.147,-11.6701],[486.867,-12.1433],[493.587,-12.6202],[500.306,-13.0978],[507.026,-13.5731],[513.745,-14.0429],[520.465,-14.5044],[527.184,-14.9544],[533.904,-15.39],[540.623,-15.8082],[547.343,-16.2058],[554.062,-16.5799],[560.782,-16.9275],[567.501,-17.2455],[574.221,-17.5309],[580.94,-17.7807],[587.66,-17.9918],[594.379,-18.1613],[601.099,-18.2861],[607.818,-18.3633],[614.538,-18.3896],[621.257,-18.3014],[627.977,-18.0872],[634.696,-17.8227],[641.416,-17.5833],[647.699,-17.3614],[653.982,-17.0832],[660.265,-16.7639],[666.549,-16.419],[672.832,-16.0638],[679.115,-15.7137],[685.398,-15.3842],[691.914,-15.0186],[698.43,-14.5878],[704.946,-14.1136],[717.978,-13.1217],[724.494,-12.6475],[730.602,-12.1826],[736.711,-11.6565],[742.82,-11.0898],[755.037,-9.9156],[761.145,-9.3488],[767.848,-8.7939],[774.55,-8.314],[781.252,-7.877],[787.954,-7.4508],[794.656,-7.0031],[804.473,-6.3515],[814.291,-5.7667],[824.108,-5.2417],[833.926,-4.7696],[843.743,-4.3436],[853.561,-3.9566],[863.378,-3.6019],[873.196,-3.2725],[883.013,-2.9614],[892.831,-2.6619],[902.648,-2.367],[912.466,-2.0698],[922.283,-1.7634],[932.1,-1.4409],[941.918,-1.0954],[951.735,-0.7199],[961.335,-0.3547],[970.934,-0.0249],[980.533,0.2722],[990.133,0.5395],[999.732,0.78],[1009.331,0.9964],[1018.931,1.1918],[1028.53,1.3689],[1038.129,1.5306],[1047.729,1.6799],[1057.328,1.8196],[1066.927,1.9525],[1076.526,2.0816],[1086.126,2.2098],[1095.725,2.3399],[1105.324,2.4747],[1114.924,2.6173],[1124.523,2.7704],[1134.122,2.9369],[1143.722,3.1198],[1153.695,3.3007],[1163.668,3.4464],[1173.642,3.5595],[1183.615,3.6427],[1193.588,3.6988],[1203.562,3.7304],[1213.535,3.7404],[1223.508,3.7313],[1233.481,3.706],[1243.455,3.6671],[1253.428,3.6173],[1263.401,3.5595],[1273.375,3.4961],[1293.321,3.3641],[1303.295,3.3007],[1313.268,3.2428],[1323.241,3.1931],[1333.215,3.1542],[1343.188,3.1289],[1353.161,3.1198],[1361.539,3.2405],[1369.916,3.5487],[1378.294,3.9643],[1386.671,4.4066],[1395.049,4.7953],[1404.694,5.2055],[1414.34,5.6599],[1423.985,6.1523],[1433.63,6.6763],[1443.275,7.2253],[1452.921,7.7931],[1462.566,8.3732],[1472.211,8.9591],[1481.856,9.5445],[1491.501,10.1229],[1501.147,10.688],[1510.792,11.2333],[1520.437,11.7525],[1530.082,12.239],[1539.728,12.6865],[1549.373,13.0886],[1559.018,13.4389],[1568.663,13.7309],[1578.309,13.9583],[1587.035,14.1183],[1595.762,14.2492],[1604.489,14.351],[1613.215,14.4237],[1621.942,14.4674],[1630.669,14.4819],[1639.002,14.4449],[1647.335,14.3523],[1664.002,14.1115],[1672.335,14.0189],[1680.669,13.9819],[2026.942,13.9819],[2033.05,13.9446],[2039.159,13.8462],[2045.268,13.707],[2057.485,13.388],[2063.594,13.2489],[2491.199,4.6968],[2509.199,4.1856],[2527.199,3.4872],[2545.199,2.7744],[2563.199,2.22],[2581.199,1.9968],[2885.55,1.9968],[2895.251,1.9408],[2904.952,1.7891],[2914.653,1.5655],[2924.354,1.2939],[2943.756,0.7029],[2953.457,0.4313],[2963.158,0.2077],[2972.859,0.0559],[2982.56,0.0],[3260.426,0.0]]},
"road/forza": {"copyright":"(C) 2005 by Charalampos Alexopoulos","len":5784.107,"segs":[[360.0,0.0],[3.919,-0.000555556],[3.919,-0.000551876],[3.919,-0.000548246],[3.919,-0.000544662],[3.919,-0.000541126],[3.919,-0.000537634],[3.919,-0.000534188],[3.919,-0.000530786],[3.919,-0.000527426],[3.919,-0.000524109],[3.919,-0.000520833],[3.919,-0.000517598],[3.919,-0.000514403],[3.919,-0.000511247],[3.919,-0.00050813],[3.919,-0.000505051],[3.919,-0.000502008],[3.919,-0.000499002],[3.919,-0.000496032],[3.919,-0.000493097],[3.919,-0.000490196],[3.919,-0.000487329],[3.919,-0.000484496],[3.919,-0.000481696],[3.919,-0.000478927],[3.919,-0.00047619],[94.248,0.00037037],[25.5,0.0],[32.07,0.00190476],[150.0,0.0],[52.36,-0.000333333],[154.5,0.0],[3.822,-0.000666667],[3.822,-0.000672269],[3.822,-0.000677966],[3.822,-0.000683761],[3.822,-0.000689655],[3.822,-0.000695652],[3.822,-0.000701754],[3.822,-0.000707965],[3.822,-0.000714286],[3.822,-0.000720721],[3.822,-0.000727273],[3.822,-0.000733945],[3.822,-0.000740741],[120.0,0.0],[3.836,-0.00358423],[3.836,-0.00352361],[3.836,-0.003465],[3.836,-0.00340832],[3.836,-0.00335345],[3.836,-0.00330033],[3.836,-0.00324886],[3.836,-0.00319898],[3.836,-0.0031506],[3.836,-0.00310366],[3.836,-0.0030581],[3.67,-0.0047619],[3.67,-0.00455781],[3.67,-0.00437048],[3.67,-0.00419795],[3.67,-0.00403852],[3.67,-0.00389076],[3.67,-0.00375343],[3.67,-0.00362546],[3.67,-0.00350593],[3.67,-0.00339403],[3.67,-0.00328906],[3.67,-0.00319038],[3.67,-0.00309745],[3.67,-0.00300978],[3.67,-0.00292694],[3.67,-0.00284853],[3.67,-0.00277422],[3.67,-0.00270369],[3.67,-0.00263665],[3.67,-0.00257286],[3.67,-0.00251208],[3.67,-0.0024541],[3.67,-0.00239875],[3.67,-0.00234583],[3.67,-0.0022952],[3.67,-0.00224671],[3.67,-0.00220022],[3.811,-0.00318979],[3.811,-0.00323248],[3.811,-0.00327633],[3.811,-0.00332138],[3.811,-0.00336768],[3.811,-0.0034153],[3.811,-0.00346428],[3.811,-0.00351469],[3.811,-0.00356659],[3.811,-0.00362004],[3.811,-0.00367512],[3.811,-0.0037319],[3.811,-0.00379046],[3.811,-0.00385089],[3.811,-0.00391328],[3.811,-0.00397772],[3.811,-0.00404433],[3.811,-0.0041132],[3.811,-0.00418445],[3.811,-0.00425822],[3.811,-0.00433463],[3.811,-0.00441384],[3.811,-0.004496],[3.811,-0.00458127],[3.811,-0.00466984],[3.811,-0.0047619],[3.916,-0.00265604],[3.916,-0.0026623],[3.916,-0.00266858],[3.916,-0.0026749],[3.916,-0.00268124],[3.916,-0.00268762],[3.916,-0.00269402],[3.916,-0.00270046],[3.916,-0.00270692],[3.916,-0.00271342],[3.916,-0.00271995],[3.916,-0.00272651],[3.916,-0.0027331],[3.916,-0.00273973],[3.916,-0.00274638],[3.916,-0.00275307],[3.916,-0.00275979],[3.916,-0.00276655],[3.916,-0.00277333],[3.916,-0.00278015],[3.916,-0.00278701],[3.916,-0.0027939],[3.916,-0.00280082],[3.916,-0.00280778],[3.916,-0.00281477],[3.916,-0.00282179],[3.916,-0.00282885],[3.916,-0.00283595],[3.916,-0.00284308],[3.916,-0.00285025],[3.916,-0.00285746],[3.916,-0.0028647],[3.916,-0.00287198],[3.916,-0.00287929],[3.916,-0.00288664],[3.916,-0.00289403],[3.916,-0.00290146],[3.916,-0.00290893],[3.916,-0.00291643],[3.916,-0.00292398],[67.5,0.0],[3.802,-0.00246914],[3.802,-0.002442],[3.802,-0.00241546],[3.802,-0.00238949],[3.802,-0.00236407],[3.802,-0.00233918],[3.802,-0.00231481],[3.802,-0.00229095],[3.802,-0.00226757],[3.802,-0.00224467],[3.802,-0.00222222],[3.802,-0.00220022],[3.802,-0.00217865],[3.802,-0.0021575],[3.802,-0.00213675],[235.5,0.0],[3.054,0.0246914],[3.054,0.0181582],[3.054,0.014359],[3.054,0.0118745],[3.054,0.0101229],[3.054,0.00882168],[3.054,0.00781686],[3.054,0.00701754],[60.0,0.0],[3.889,-0.000740741],[3.889,-0.000745098],[3.889,-0.000749507],[3.889,-0.000753968],[3.889,-0.000758483],[3.889,-0.000763052],[3.889,-0.000767677],[3.889,-0.000772358],[3.889,-0.000777096],[3.889,-0.000781893],[3.889,-0.000786749],[3.889,-0.000791667],[3.889,-0.000796646],[3.889,-0.000801688],[3.889,-0.000806794],[3.889,-0.000811966],[3.889,-0.000817204],[3.889,-0.000822511],[3.889,-0.000827887],[3.889,-0.000833333],[276.0,0.0],[78.54,-0.0133333],[3.627,-0.0144928],[3.627,-0.0141844],[3.627,-0.0138889],[3.627,-0.0136054],[3.627,-0.0133333],[3.627,-0.0130719],[3.627,-0.0128205],[3.627,-0.0125786],[3.627,-0.0123457],[3.627,-0.0121212],[3.627,-0.0119048],[3.407,-0.0133333],[3.407,-0.0122549],[3.407,-0.0113379],[3.407,-0.0105485],[3.407,-0.00986193],[3.407,-0.00925926],[228.0,0.0],[24.086,-0.0144928],[3.303,-0.0277778],[3.303,-0.0311526],[3.303,-0.035461],[3.303,-0.0411523],[3.303,-0.0490196],[3.303,-0.0606061],[355.5,0.0],[3.765,0.00497512],[3.765,0.00495495],[3.765,0.00493495],[3.765,0.0049151],[3.765,0.00489542],[3.765,0.00487589],[3.765,0.00485651],[3.765,0.00483729],[3.765,0.00481822],[3.765,0.0047993],[3.765,0.00478053],[3.765,0.0047619],[646.5,0.0],[3.589,0.00925926],[3.589,0.00990099],[3.589,0.0106383],[3.589,0.0114943],[3.589,0.0125],[3.589,0.0136986],[3.589,0.0151515],[3.589,0.0169492],[3.589,0.0192308],[3.589,0.0222222],[3.578,0.025],[3.578,0.0215054],[3.578,0.0188679],[3.578,0.0168067],[3.578,0.0151515],[3.578,0.0137931],[3.578,0.0126582],[3.578,0.0116959],[3.578,0.0108696],[3.699,-0.00980392],[3.699,-0.0100262],[3.699,-0.0102587],[3.699,-0.0105023],[3.699,-0.0107577],[3.699,-0.0110259],[3.699,-0.0113078],[3.699,-0.0116044],[3.699,-0.0119171],[3.699,-0.0122471],[3.699,-0.0125958],[3.699,-0.0129651],[3.699,-0.0133566],[3.699,-0.0137725],[3.699,-0.0142151],[3.699,-0.0146871],[3.699,-0.0151915],[3.699,-0.0157319],[3.699,-0.0163121],[3.699,-0.0169367],[3.699,-0.017611],[3.699,-0.0183413],[3.699,-0.0191348],[3.699,-0.02],[3.408,0.030303],[3.408,0.0257009],[3.408,0.0223124],[3.408,0.0197133],[3.408,0.0176565],[3.408,0.0159884],[3.408,0.0146082],[3.408,0.0134474],[3.408,0.0124575],[3.408,0.0116034],[3.408,0.0108588],[3.408,0.0102041],[3.581,0.00966184],[3.581,0.00847099],[3.581,0.00754148],[3.581,0.00679579],[3.581,0.00618429],[3.581,0.00567376],[3.581,0.00524109],[3.581,0.00486973],[3.581,0.00454752],[3.581,0.0042653],[3.581,0.00401606],[951.0,0.0],[3.96,-0.0119048],[3.96,-0.0119689],[3.96,-0.0120337],[3.96,-0.0120992],[3.96,-0.0121655],[3.96,-0.0122324],[3.96,-0.0123001],[3.96,-0.0123686],[3.96,-0.0124378],[3.96,-0.0125078],[3.96,-0.0125786],[3.96,-0.0126502],[3.96,-0.0127226],[3.96,-0.0127959],[3.96,-0.01287],[3.96,-0.012945],[3.96,-0.0130208],[3.96,-0.0130976],[3.96,-0.0131752],[3.96,-0.0132538],[3.96,-0.0133333],[61.523,-0.0133333],[22.5,0.0],[3.704,-0.00508906],[3.704,-0.00521999],[3.704,-0.00535783],[3.704,-0.00550314],[3.704,-0.00565657],[3.704,-0.00581879],[3.704,-0.00599059],[3.704,-0.00617284],[3.704,-0.00636653],[3.704,-0.00657277],[3.704,-0.00679282],[3.704,-0.00702811],[3.704,-0.00728029],[3.704,-0.00755124],[3.704,-0.00784314],[3.578,-0.00634921],[3.578,-0.00661578],[3.578,-0.00690571],[3.578,-0.00722222],[3.578,-0.00756914],[3.578,-0.00795107],[3.578,-0.00837359],[3.578,-0.00884354],[3.578,-0.00936937],[3.578,-0.00996169],[3.578,-0.0106339],[3.578,-0.0114035],[3.578,-0.0122931],[3.578,-0.0133333],[60.0,0.0],[3.795,-0.00524934],[3.795,-0.00519584],[3.795,-0.00514342],[3.795,-0.00509205],[3.795,-0.00504169],[3.795,-0.00499232],[3.795,-0.00494391],[3.795,-0.00489642],[3.795,-0.00484984],[3.795,-0.00480414],[3.795,-0.00475929],[3.795,-0.00471527],[3.795,-0.00467206],[3.795,-0.00462963],[3.875,-0.00243902],[3.875,-0.00246262],[3.875,-0.00248668],[3.875,-0.00251121],[3.875,-0.00253623],[3.875,-0.00256176],[3.875,-0.0025878],[3.875,-0.00261438],[3.875,-0.00264151],[3.875,-0.00266921],[3.875,-0.0026975],[3.875,-0.00272639],[3.875,-0.00275591],[3.875,-0.00278607],[3.875,-0.0028169],[296.5,0.0],[2.58,-0.00028169],[2.58,-0.000293245],[2.58,-0.000305788],[2.58,-0.000319452],[2.58,-0.000334394],[2.58,-0.000350802],[2.58,-0.000368904],[2.58,-0.000388976],[2.58,-0.000411358],[2.58,-0.000436472],[2.58,-0.000464853],[2.58,-0.000497181],[2.58,-0.000534342],[2.58,-0.000577506],[2.58,-0.000628257],[2.58,-0.000688788],[2.58,-0.000762225],[2.58,-0.000853192],[2.58,-0.000968813],[2.58,-0.00112068],[2.58,-0.00132902],[2.58,-0.0016325],[2.58,-0.0021156],[2.58,-0.00300481]],"turn":-6.28291,"width":11.0,"z":[[0.0,0.0],[3.871,-0.0004],[7.742,-0.0014],[11.613,-0.003],[15.484,-0.0052],[19.355,-0.0079],[23.226,-0.0109],[27.097,-0.0142],[30.968,-0.0178],[34.839,-0.0215],[38.71,-0.0254],[42.581,-0.0292],[46.452,-0.0331],[50.323,-0.0368],[54.194,-0.0403],[58.065,-0.0435],[61.935,-0.0464],[65.806,-0.0489],[69.677,-0.0509],[73.548,-0.0523],[77.419,-0.0532],[81.29,-0.0533],[85.161,-0.0526],[89.032,-0.0511],[92.903,-0.0487],[96.774,-0.0453],[100.645,-0.0408],[104.516,-0.0352],[108.387,-0.0284],[112.258,-0.0203],[116.129,-0.0109],[120.0,0.0],[123.934,0.0127],[127.869,0.0272],[131.803,0.0433],[135.738,0.0612],[139.672,0.0807],[143.607,0.1017],[147.541,0.1243],[151.475,0.1484],[155.41,0.174],[159.344,0.2009],[163.279,0.2292],[167.213,0.2589],[171.148,0.2898],[175.082,0.3219],[179.016,0.3552],[182.951,0.3897],[186.885,0.4253],[190.82,0.4619],[194.754,0.4995],[198.689,0.538],[202.623,0.5775],[206.557,0.6179],[210.492,0.6591],[214.426,0.7011],[218.361,0.7438],[222.295,0.7872],[226.23,0.8313],[230.164,0.876],[234.098,0.9212],[238.033,0.9669],[241.967,1.0132],[245.902,1.0598],[249.836,1.1069],[253.77,1.1543],[257.705,1.2019],[261.639,1.2499],[265.574,1.298],[269.508,1.3463],[273.443,1.3947],[277.377,1.4432],[281.311,1.4917],[285.246,1.5402],[289.18,1.5887],[293.115,1.637],[297.049,1.6852],[300.984,1.7332],[304.918,1.781],[308.852,1.8285],[312.787,1.8756],[316.721,1.9224],[320.656,1.9688],[324.59,2.0147],[328.525,2.0601],[332.459,2.105],[336.393,2.1493],[340.328,2.1929],[344.262,2.2359],[348.197,2.2781],[352.131,2.3196],[356.066,2.3602],[360.0,2.4],[363.919,2.4363],[367.837,2.4669],[371.756,2.4922],[375.674,2.5125],[379.593,2.5281],[383.512,2.5394],[387.43,2.5468],[391.349,2.5506],[395.268,2.5511],[399.186,2.5487],[403.105,2.5438],[407.023,2.5366],[410.942,2.5276],[414.861,2.5171],[418.779,2.5054],[422.698,2.4929],[426.616,2.48],[430.535,2.4669],[434.454,2.4541],[438.372,2.4418],[442.291,2.4305],[446.209,2.4204],[450.128,2.412],[454.047,2.4056],[457.965,2.4015],[461.884,2.4],[613.702,2.4],[617.649,2.398],[621.597,2.3921],[625.544,2.3828],[629.492,2.3703],[633.439,2.3549],[637.386,2.337],[641.334,2.317],[645.281,2.295],[649.228,2.2716],[653.176,2.2469],[657.123,2.2214],[661.071,2.1953],[665.018,2.169],[668.965,2.1428],[672.913,2.1171],[676.86,2.0921],[680.807,2.0682],[684.755,2.0457],[692.649,2.0043],[696.597,1.9818],[700.544,1.9579],[704.492,1.9329],[708.439,1.9072],[712.386,1.881],[716.334,1.8547],[720.281,1.8286],[724.228,1.8031],[728.176,1.7784],[732.123,1.755],[736.071,1.733],[740.018,1.713],[743.965,1.6951],[747.913,1.6797],[751.86,1.6672],[755.807,1.6579],[759.755,1.652],[763.702,1.65],[861.062,1.65],[864.895,1.6488],[868.729,1.6455],[872.562,1.6404],[876.395,1.6341],[880.229,1.6269],[887.895,1.6117],[891.729,1.6046],[895.562,1.5982],[899.395,1.5932],[903.229,1.5899],[907.062,1.5887],[910.895,1.59],[914.729,1.5943],[918.562,1.6021],[922.395,1.6137],[926.229,1.6295],[930.062,1.65],[933.744,1.6776],[937.426,1.7157],[941.107,1.7634],[944.789,1.8197],[948.471,1.8837],[952.153,1.9545],[955.835,2.0313],[959.517,2.113],[963.198,2.1988],[966.88,2.2878],[970.562,2.379],[974.384,2.4781],[978.206,2.5835],[982.028,2.6947],[985.851,2.8109],[989.673,2.9314],[993.495,3.0556],[997.317,3.1828],[1001.139,3.3123],[1004.962,3.4435],[1008.784,3.5756],[1012.606,3.7079],[1016.428,3.8399],[1020.25,3.9707],[1024.198,4.1046],[1028.145,4.2377],[1032.092,4.3702],[1036.04,4.5023],[1039.987,4.6341],[1043.934,4.7658],[1047.882,4.8974],[1051.829,5.029],[1055.777,5.1609],[1059.724,5.2932],[1063.671,5.4259],[1067.619,5.5592],[1071.566,5.6933],[1075.513,5.8283],[1079.461,5.9642],[1083.408,6.1013],[1087.355,6.2397],[1091.303,6.3794],[1095.25,6.5207],[1099.0,6.6552],[1102.75,6.7887],[1106.5,6.9215],[1114.0,7.1866],[1117.75,7.3195],[1121.5,7.453],[1125.25,7.5874],[1129.0,7.7231],[1132.75,7.8603],[1136.5,7.9994],[1140.25,8.1407],[1144.087,8.2866],[1147.923,8.4322],[1151.759,8.5778],[1155.596,8.7238],[1159.432,8.8707],[1163.269,9.0188],[1167.105,9.1685],[1170.941,9.3201],[1174.778,9.4741],[1178.614,9.6309],[1182.451,9.7907],[1186.121,9.9527],[1189.791,10.1138],[1193.461,10.2744],[1197.131,10.4343],[1200.801,10.5938],[1204.471,10.7529],[1208.142,10.9117],[1211.812,11.0703],[1219.152,11.3873],[1222.822,11.546],[1226.492,11.7048],[1230.162,11.8638],[1233.833,12.0233],[1237.503,12.1833],[1241.173,12.3438],[1244.843,12.505],[1248.513,12.6669],[1252.183,12.8298],[1255.853,12.9935],[1259.524,13.1583],[1263.194,13.3243],[1266.864,13.4915],[1270.534,13.66],[1274.204,13.83],[1277.874,14.0015],[1281.544,14.1746],[1285.355,14.3495],[1289.166,14.526],[1292.976,14.7041],[1296.787,14.8836],[1300.597,15.0646],[1304.408,15.2468],[1308.218,15.4301],[1312.029,15.6146],[1315.839,15.7999],[1319.65,15.9862],[1323.46,16.1732],[1327.271,16.3609],[1331.082,16.5491],[1334.892,16.7377],[1338.703,16.9267],[1342.513,17.1159],[1346.324,17.3053],[1350.134,17.4947],[1353.945,17.6841],[1357.755,17.8732],[1361.566,18.0621],[1365.377,18.2506],[1369.187,18.4387],[1372.998,18.6261],[1376.808,18.8129],[1380.619,18.9989],[1537.244,26.523],[1540.994,26.7087],[1548.494,27.0939],[1552.244,27.2797],[1555.994,27.4516],[1559.744,27.603],[1563.494,27.7452],[1567.244,27.893],[1570.994,28.0445],[1578.494,28.3514],[1582.244,28.503],[1585.994,28.6508],[1589.744,28.793],[1593.494,28.9277],[1597.244,29.053],[1600.994,29.167],[1604.744,29.268],[1608.546,29.3691],[1612.348,29.4805],[1616.149,29.5994],[1619.951,29.7234],[1627.554,29.9765],[1631.356,30.1005],[1635.157,30.2194],[1638.959,30.3307],[1642.76,30.4319],[1646.562,30.5204],[1650.364,30.5936],[1654.165,30.649],[1657.967,30.6842],[1661.769,30.6964],[1774.269,30.6964],[1778.236,30.6945],[1782.204,30.6889],[1786.172,30.6797],[1790.14,30.667],[1794.107,30.651],[1798.075,30.6318],[1802.043,30.6094],[1806.01,30.5841],[1809.978,30.556],[1813.946,30.5251],[1817.914,30.4916],[1821.881,30.4556],[1825.849,30.4173],[1829.817,30.3768],[1833.785,30.3341],[1837.752,30.2895],[1841.72,30.243],[1845.688,30.1948],[1849.656,30.1449],[1853.623,30.0936],[1857.591,30.0409],[1861.559,29.987],[1865.527,29.932],[1869.494,29.876],[1873.462,29.8191],[1877.43,29.7614],[1881.398,29.7032],[1885.365,29.6444],[1889.333,29.5853],[1893.301,29.5259],[1897.269,29.4664],[1900.323,29.4083],[1903.377,29.3429],[1906.431,29.2719],[1909.485,29.1969],[1912.539,29.1197],[1915.594,29.042],[1918.648,28.9653],[1921.702,28.8915],[1925.452,28.8148],[1929.202,28.735],[1932.952,28.6528],[1936.702,28.569],[1940.452,28.4843],[1944.202,28.3993],[1947.952,28.3148],[1951.702,28.2315],[1955.452,28.1501],[1959.202,28.0712],[1962.952,27.9956],[1966.702,27.924],[1970.452,27.8571],[1974.202,27.7956],[1977.952,27.7401],[1981.702,27.6915],[1985.591,27.6426],[1989.481,27.5896],[1993.37,27.5334],[1997.259,27.4747],[2001.148,27.414],[2005.038,27.3522],[2008.927,27.29],[2012.816,27.2279],[2016.706,27.1668],[2020.595,27.1074],[2024.484,27.0502],[2028.374,26.9962],[2032.263,26.9458],[2036.152,26.8999],[2040.041,26.8591],[2043.931,26.8242],[2047.82,26.7958],[2051.709,26.7746],[2055.599,26.7614],[2059.488,26.7569],[2086.488,26.7569],[2090.435,26.7595],[2094.383,26.7671],[2098.33,26.7795],[2102.277,26.7967],[2106.225,26.8184],[2110.172,26.8445],[2114.119,26.8748],[2118.067,26.9091],[2122.014,26.9473],[2125.962,26.9893],[2129.909,27.0347],[2133.856,27.0836],[2137.804,27.1357],[2141.751,27.1909],[2145.698,27.2489],[2149.646,27.3097],[2153.593,27.3731],[2157.541,27.4389],[2161.488,27.5069],[2165.435,27.577],[2169.383,27.649],[2173.33,27.7227],[2177.277,27.7981],[2181.225,27.8748],[2185.172,27.9529],[2189.119,28.032],[2193.067,28.112],[2197.014,28.1928],[2200.962,28.2742],[2204.909,28.3561],[2208.856,28.4382],[2212.804,28.5204],[2216.751,28.6026],[2220.698,28.6845],[2224.646,28.7661],[2228.593,28.8471],[2232.541,28.9275],[2236.488,29.0069],[2240.463,29.0892],[2244.438,29.1766],[2248.413,29.2682],[2252.388,29.3631],[2256.363,29.4603],[2260.338,29.559],[2264.313,29.6583],[2268.288,29.7574],[2272.263,29.8552],[2276.238,29.951],[2280.213,30.0437],[2284.188,30.1326],[2288.163,30.2167],[2292.138,30.2952],[2296.113,30.3671],[2300.088,30.4315],[2304.063,30.4876],[2308.038,30.5345],[2312.013,30.5712],[2315.988,30.5969],[2319.888,30.6258],[2323.788,30.664],[2327.688,30.6975],[2331.588,30.7123],[2335.488,30.6944],[2339.415,30.6511],[2343.342,30.6],[2347.269,30.5416],[2351.196,30.4764],[2355.123,30.4048],[2359.05,30.3273],[2362.977,30.2444],[2366.904,30.1566],[2370.831,30.0642],[2374.758,29.9679],[2378.685,29.868],[2382.612,29.7651],[2386.539,29.6596],[2390.466,29.552],[2394.393,29.4427],[2398.32,29.3322],[2402.247,29.221],[2406.174,29.1096],[2410.101,28.9984],[2414.028,28.888],[2417.655,28.7831],[2421.282,28.6726],[2424.91,28.5569],[2428.537,28.4363],[2432.164,28.3112],[2435.792,28.182],[2439.419,28.0489],[2443.047,27.9124],[2446.674,27.7729],[2450.301,27.6306],[2453.929,27.486],[2457.336,27.3467],[2464.15,27.0656],[2467.557,26.9263],[2470.964,26.7892],[2474.371,26.6556],[2478.341,26.5057],[2482.312,26.3575],[2486.282,26.211],[2490.253,26.0662],[2494.224,25.9228],[2498.194,25.781],[2502.165,25.6405],[2506.135,25.5013],[2510.106,25.3633],[2514.077,25.2265],[2518.047,25.0907],[2522.018,24.9558],[2525.988,24.8218],[2529.959,24.6887],[2533.929,24.5562],[2537.9,24.4244],[2541.871,24.2931],[2545.753,24.1659],[2549.635,24.0404],[2553.518,23.9165],[2557.4,23.7942],[2561.282,23.6733],[2565.165,23.5537],[2569.047,23.4353],[2572.929,23.318],[2576.812,23.2018],[2580.694,23.0865],[2584.577,22.972],[2588.459,22.8582],[2592.341,22.7451],[2596.224,22.6324],[2600.106,22.5202],[2603.988,22.4083],[2607.871,22.2966],[2611.753,22.185],[2615.635,22.0735],[2619.518,21.9618],[2623.4,21.85],[2627.282,21.7379],[2631.165,21.6253],[2635.047,21.5123],[2638.929,21.3987],[2642.812,21.2844],[2646.694,21.1694],[2650.577,21.0534],[2654.459,20.9364],[2658.341,20.8183],[2662.224,20.6991],[2666.106,20.5785],[2669.988,20.4566],[2673.871,20.3331],[2677.433,20.2166],[2680.996,20.0958],[2684.558,19.9716],[2688.121,19.8451],[2691.683,19.7172],[2695.246,19.589],[2698.808,19.4615],[2702.371,19.3356],[2726.456,18.4926],[2746.275,17.7486],[2749.875,17.6209],[2753.475,17.4914],[2757.075,17.3628],[2760.675,17.2377],[2764.275,17.1186],[2768.025,16.9995],[2771.775,16.8821],[2775.525,16.7662],[2779.275,16.6517],[2783.025,16.5384],[2786.775,16.426],[2790.525,16.3145],[2794.275,16.2036],[2798.025,16.0932],[2801.775,15.983],[2805.525,15.873],[2809.275,15.763],[2813.025,15.6527],[2816.775,15.5419],[2820.525,15.4306],[2824.275,15.3186],[2828.025,15.204],[2831.775,15.0866],[2835.525,14.9679],[2839.275,14.8498],[2843.025,14.7341],[2846.775,14.6225],[2850.525,14.5167],[2854.275,14.4186],[2858.175,14.3227],[2862.075,14.2299],[2865.975,14.1401],[2869.875,14.0529],[2873.775,13.9683],[2877.675,13.8859],[2881.575,13.8056],[2885.475,13.7272],[2889.375,13.6505],[2893.275,13.5752],[2897.175,13.5012],[2901.075,13.4283],[2904.975,13.3562],[2908.875,13.2848],[2912.775,13.2139],[2916.675,13.1431],[2920.575,13.0724],[2924.475,13.0016],[2928.375,12.9304],[2932.275,12.8586],[2936.175,12.786],[2940.075,12.7125],[2943.975,12.6377],[2947.875,12.5616],[2951.775,12.4838],[2955.675,12.4043],[2959.575,12.3227],[2963.475,12.239],[2967.375,12.1528],[2971.275,12.064],[2975.175,11.9723],[2979.075,11.8777],[2982.975,11.7798],[2986.875,11.6784],[2990.775,11.5734],[2994.675,11.4646],[2998.575,11.3517],[3002.475,11.2345],[3006.375,11.1129],[3010.275,10.9866],[3014.253,10.8538],[3018.232,10.7179],[3022.21,10.5791],[3026.188,10.4375],[3030.166,10.2931],[3034.145,10.1461],[3038.123,9.9965],[3042.101,9.8444],[3046.079,9.6899],[3050.058,9.5331],[3054.036,9.3741],[3058.014,9.213],[3061.993,9.0499],[3065.971,8.8848],[3069.949,8.7178],[3073.927,8.5492],[3077.906,8.3788],[3081.884,8.2068],[3085.862,8.0334],[3089.84,7.8586],[3093.819,7.6824],[3097.797,7.5051],[3101.775,7.3266],[3105.54,7.1529],[3109.306,6.9713],[3113.071,6.7829],[3116.836,6.5885],[3120.601,6.389],[3124.367,6.1855],[3128.132,5.9788],[3131.897,5.77],[3135.663,5.5599],[3139.428,5.3494],[3143.193,5.1396],[3146.958,4.9314],[3150.708,4.7251],[3154.458,4.518],[3158.208,4.3095],[3161.958,4.0989],[3165.708,3.8855],[3169.458,3.6686],[3173.208,3.4475],[3176.958,3.2214],[3180.906,2.9721],[3184.853,2.7075],[3188.801,2.4302],[3192.748,2.1426],[3196.695,1.8474],[3200.643,1.5472],[3204.59,1.2444],[3208.537,0.9417],[3212.485,0.6416],[3216.432,0.3466],[3220.379,0.0594],[3224.327,-0.2176],[3228.274,-0.4817],[3232.222,-0.7304],[3236.169,-0.9612],[3240.116,-1.1715],[3244.064,-1.3587],[3248.011,-1.5202],[3251.958,-1.6536],[3255.906,-1.7749],[3259.853,-1.9011],[3263.801,-2.031],[3267.748,-2.1631],[3271.695,-2.2963],[3275.643,-2.4291],[3279.59,-2.5602],[3283.537,-2.6884],[3287.485,-2.8124],[3291.432,-2.9307],[3295.379,-3.0422],[3299.327,-3.1455],[3303.274,-3.2393],[3307.222,-3.3222],[3311.169,-3.393],[3315.116,-3.4503],[3319.064,-3.4929],[3323.011,-3.5195],[3326.958,-3.5286],[3330.906,-3.5245],[3334.853,-3.5124],[3338.801,-3.4927],[3342.748,-3.4656],[3346.695,-3.4315],[3350.643,-3.3908],[3354.59,-3.3437],[3358.537,-3.2906],[3362.485,-3.2319],[3366.432,-3.1677],[3370.379,-3.0986],[3374.327,-3.0247],[3378.274,-2.9465],[3382.222,-2.8642],[3386.169,-2.7782],[3390.116,-2.6888],[3394.064,-2.5964],[3398.011,-2.5012],[3401.958,-2.4036],[3405.878,-2.3031],[3409.797,-2.198],[3413.716,-2.0885],[3417.636,-1.9751],[3421.555,-1.8581],[3425.475,-1.7379],[3429.394,-1.6148],[3433.313,-1.4892],[3437.233,-1.3615],[3441.152,-1.2321],[3445.071,-1.1012],[3448.991,-0.9694],[3452.91,-0.8369],[3456.829,-0.7041],[3460.749,-0.5714],[3464.668,-0.4391],[3468.587,-0.3076],[3472.507,-0.1774],[3476.426,-0.0487],[3480.346,0.0781],[3484.265,0.2026],[3488.184,0.3245],[3492.104,0.4434],[3496.023,0.5588],[3499.942,0.6705],[3503.862,0.7781],[3507.781,0.8812],[3511.7,0.9795],[3515.62,1.0725],[3519.539,1.1599],[3523.458,1.2414],[3527.406,1.3233],[3531.353,1.4105],[3535.301,1.5019],[3539.248,1.5966],[3543.195,1.6936],[3547.143,1.7919],[3551.09,1.8905],[3555.037,1.9885],[3558.985,2.0848],[3562.932,2.1785],[3566.879,2.2686],[3570.827,2.3541],[3574.774,2.434],[3578.722,2.5074],[3582.669,2.5732],[3586.616,2.6305],[3590.564,2.6783],[3594.511,2.7156],[3598.458,2.7414],[3602.358,2.7615],[3606.258,2.7825],[3610.158,2.8045],[3614.058,2.8273],[3617.958,2.8509],[3621.858,2.875],[3625.758,2.8998],[3629.658,2.9249],[3633.558,2.9504],[3637.458,2.9762],[3641.358,3.0021],[3645.258,3.0281],[3649.158,3.0541],[3653.058,3.0799],[3656.958,3.1056],[3660.858,3.1308],[3664.758,3.1557],[3668.658,3.1801],[3672.558,3.2039],[3676.458,3.2269],[3680.358,3.2492],[3684.258,3.2706],[3688.158,3.291],[3692.058,3.3103],[3695.958,3.3284],[3699.858,3.3453],[3703.758,3.3608],[3707.658,3.3748],[3711.558,3.3872],[3715.458,3.3981],[3719.358,3.4071],[3723.258,3.4143],[3727.158,3.4196],[3731.058,3.4228],[3734.958,3.4239],[3738.858,3.4263],[3742.758,3.4329],[3746.658,3.4426],[3750.558,3.4544],[3758.358,3.4801],[3762.258,3.4919],[3766.158,3.5016],[3770.058,3.5082],[3773.958,3.5106],[3777.858,3.5078],[3781.758,3.4988],[3785.658,3.4825],[3789.558,3.4579],[3793.458,3.4239],[3797.047,3.3885],[3800.635,3.3586],[3804.224,3.3328],[3807.813,3.3099],[3814.99,3.2669],[3818.578,3.2439],[3822.167,3.2182],[3825.755,3.1883],[3829.344,3.1529],[3832.922,3.1107],[3836.499,3.0628],[3843.655,2.9614],[3847.233,2.9135],[3850.81,2.8713],[3854.388,2.8376],[3857.966,2.8154],[3861.544,2.8073],[3865.242,2.8092],[3868.941,2.8146],[3872.64,2.8233],[3876.339,2.8348],[3880.038,2.8489],[3883.737,2.8653],[3887.435,2.8837],[3891.134,2.9036],[3894.833,2.9248],[3898.532,2.947],[3902.231,2.9698],[3909.628,3.0162],[3913.327,3.039],[3917.026,3.0612],[3920.725,3.0824],[3924.424,3.1024],[3928.122,3.1207],[3931.821,3.1371],[3935.52,3.1512],[3939.219,3.1628],[3942.918,3.1714],[3946.617,3.1768],[3950.315,3.1787],[3953.723,3.1823],[3957.131,3.1923],[3960.539,3.2073],[3963.947,3.2261],[3967.355,3.2475],[3974.171,3.2928],[3977.579,3.3142],[3980.987,3.333],[3984.395,3.3481],[3987.803,3.358],[3991.211,3.3616],[4080.097,3.3616],[4083.779,3.3586],[4087.46,3.3498],[4091.142,3.3353],[4094.824,3.3154],[4098.506,3.2901],[4102.188,3.2597],[4105.869,3.2244],[4109.551,3.1844],[4113.233,3.1398],[4116.915,3.0908],[4120.597,3.0376],[4124.505,2.9775],[4128.413,2.9144],[4132.32,2.8486],[4136.228,2.7802],[4140.136,2.7093],[4144.044,2.6362],[4147.952,2.561],[4151.86,2.4838],[4155.768,2.4048],[4159.676,2.3242],[4163.584,2.2422],[4167.491,2.1588],[4171.399,2.0743],[4175.307,1.9889],[4179.215,1.9026],[4183.123,1.8157],[4187.031,1.7283],[4190.939,1.6405],[4198.755,1.4647],[4202.663,1.377],[4206.57,1.2896],[4210.478,1.2026],[4214.386,1.1164],[4218.294,1.0309],[4222.202,0.9464],[4226.11,0.8631],[4230.018,0.781],[4233.926,0.7004],[4237.834,0.6214],[4241.741,0.5443],[4245.649,0.469],[4249.557,0.3959],[4253.465,0.325],[4257.373,0.2566],[4261.281,0.1908],[4265.189,0.1278],[4269.097,0.0676],[4273.004,0.0077],[4276.911,-0.0548],[4280.818,-0.1196],[4284.725,-0.1866],[4288.632,-0.2555],[4292.539,-0.3262],[4296.446,-0.3985],[4300.353,-0.4722],[4304.26,-0.5471],[4308.166,-0.623],[4312.073,-0.6998],[4315.98,-0.7771],[4319.887,-0.8549],[4323.794,-0.933],[4327.701,-1.0111],[4331.608,-1.0891],[4335.515,-1.1668],[4339.422,-1.244],[4343.329,-1.3205],[4347.236,-1.3961],[4351.143,-1.4706],[4355.05,-1.5438],[4358.957,-1.6156],[4362.864,-1.6858],[4366.771,-1.7541],[4370.678,-1.8203],[4374.585,-1.8844],[4378.492,-1.946],[4382.399,-2.0051],[4386.306,-2.0614],[4390.213,-2.1146],[4394.12,-2.1647],[4398.027,-2.2115],[4401.934,-2.2547],[4405.841,-2.2942],[4409.748,-2.3297],[4413.655,-2.3611],[4417.562,-2.3882],[4421.469,-2.4108],[4425.376,-2.4287],[4429.283,-2.4417],[4433.19,-2.4497],[4437.097,-2.4524],[5204.332,-2.4524],[5207.91,-2.4549],[5211.488,-2.4616],[5215.066,-2.4714],[5218.644,-2.4831],[5222.222,-2.4956],[5225.8,-2.5077],[5229.378,-2.5183],[5232.956,-2.5262],[5236.534,-2.5302],[5240.112,-2.5293],[5243.69,-2.5222],[5247.268,-2.5077],[5250.846,-2.4849],[5254.424,-2.4524],[5258.174,-2.4102],[5261.924,-2.3593],[5265.674,-2.3011],[5269.424,-2.2368],[5273.174,-2.1675],[5276.924,-2.0945],[5280.674,-2.0191],[5288.174,-1.8657],[5291.924,-1.7903],[5295.674,-1.7173],[5299.424,-1.648],[5303.174,-1.5836],[5306.924,-1.5254],[5310.674,-1.4746],[5314.424,-1.4324],[5318.219,-1.3913],[5322.014,-1.3446],[5325.809,-1.2932],[5329.604,-1.2382],[5333.399,-1.1803],[5337.194,-1.1206],[5344.784,-0.9992],[5348.579,-0.9395],[5352.374,-0.8817],[5356.169,-0.8266],[5359.964,-0.7752],[5363.759,-0.7285],[5367.554,-0.6874],[5371.43,-0.6474],[5375.305,-0.6053],[5379.18,-0.5616],[5383.055,-0.5169],[5390.805,-0.4265],[5394.68,-0.3818],[5398.555,-0.3382],[5402.43,-0.2961],[5406.305,-0.256],[5410.18,-0.2186],[5414.055,-0.1842],[5417.93,-0.1535],[5421.805,-0.1269],[5425.68,-0.105],[5429.43,-0.0868],[5433.18,-0.0699],[5436.93,-0.0546],[5440.68,-0.0413],[5444.43,-0.0303],[5448.18,-0.0221],[5451.93,-0.0168],[5455.68,-0.015],[5722.18,-0.015],[5724.76,-0.015],[5727.341,-0.0147],[5729.921,-0.0144],[5732.501,-0.0139],[5735.081,-0.0133],[5737.662,-0.0127],[5740.242,-0.0119],[5742.822,-0.0111],[5745.403,-0.0103],[5747.983,-0.0094],[5750.563,-0.0085],[5755.724,-0.0066],[5758.304,-0.0057],[5760.884,-0.0048],[5763.465,-0.0039],[5766.045,-0.0031],[5768.625,-0.0023],[5771.206,-0.0017],[5773.786,-0.0011],[5776.366,-0.0006],[5778.946,-0.0003],[5781.527,-0.0001],[5784.107,0.0]]},
"road/g-track-1": {"copyright":"(C) 2000-2005 C. Guionneau, Bernhard Wymann","len":2057.557,"segs":[[352.708,0.0],[52.36,0.01],[20.0,0.0],[157.08,0.01],[10.0,0.0],[314.159,-0.005],[25.0,0.0],[94.248,0.0166667],[50.0,0.0],[146.608,0.0166667],[50.0,0.0],[55.851,-0.0125],[408.8,0.0],[17.453,-0.01],[120.0,0.0],[183.291,0.0142832]],"turn":6.28319,"width":15.0,"z":[[0.0,0.0],[149.993,0.0],[160.422,0.0089],[170.85,0.0343],[181.279,0.0741],[191.707,0.1262],[202.136,0.1886],[212.565,0.2593],[222.993,0.3361],[233.422,0.417],[254.279,0.583],[264.708,0.6639],[275.136,0.7407],[285.565,0.8114],[295.993,0.8738],[306.422,0.9259],[316.851,0.9657],[327.279,0.9911],[337.708,1.0],[352.708,1.0],[359.253,1.0215],[365.798,1.0781],[372.343,1.1582],[385.433,1.3418],[391.978,1.4219],[398.523,1.4785],[405.068,1.5],[1025.554,1.5],[1030.554,1.514],[1035.554,1.552],[1040.554,1.608],[1045.554,1.676],[1055.554,1.824],[1060.554,1.892],[1065.554,1.948],[1070.554,1.986],[1075.554,2.0],[1222.162,2.0],[1227.162,1.986],[1232.162,1.948],[1237.162,1.892],[1242.162,1.824],[1252.162,1.676],[1257.162,1.608],[1262.162,1.552],[1267.162,1.514],[1272.162,1.5],[1277.747,1.486],[1283.332,1.448],[1288.917,1.392],[1294.502,1.324],[1305.672,1.176],[1311.257,1.108],[1316.843,1.052],[1322.428,1.014],[1328.013,1.0],[1333.893,0.972],[1339.773,0.896],[1345.653,0.784],[1351.533,0.648],[1363.293,0.352],[1369.173,0.216],[1375.053,0.104],[1380.933,0.028],[1386.813,0.0],[1394.313,0.058],[1401.813,0.224],[1409.313,0.486],[1416.813,0.832],[1424.313,1.25],[1431.813,1.728],[1439.313,2.254],[1446.813,2.816],[1454.313,3.402],[1469.313,4.598],[1476.813,5.184],[1484.313,5.746],[1491.813,6.272],[1499.313,6.75],[1506.813,7.168],[1514.313,7.514],[1521.813,7.776],[1529.313,7.942],[1536.813,8.0],[1544.313,7.942],[1551.813,7.776],[1559.313,7.514],[1566.813,7.168],[1574.313,6.75],[1581.813,6.272],[1589.313,5.746],[1596.813,5.184],[1604.313,4.598],[1619.313,3.402],[1626.813,2.816],[1634.313,2.254],[1641.813,1.728],[1649.313,1.25],[1656.813,0.832],[1664.313,0.486],[1671.813,0.224],[1679.313,0.058],[1686.813,0.0],[2057.557,0.0]]},
"road/g-track-2": {"copyright":"(C) 2000 C. Guionneau","len":3185.827,"segs":[[186.01,0.0],[104.72,-0.005],[150.0,0.0],[47.124,-0.0111111],[150.0,0.0],[104.72,0.01],[62.832,0.0166667],[100.0,0.0],[52.36,0.02],[500.0,0.0],[52.36,-0.02],[34.907,0.02],[125.664,0.0111111],[52.36,0.00666667],[52.36,-0.00666667],[450.0,0.0],[130.9,0.00666667],[52.36,0.01],[52.36,-0.01],[147.9,0.0],[226.893,0.01],[350.0,0.0]],"turn":6.28319,"width":15.0,"z":[[0.0,0.0],[100.0,0.0],[104.301,-0.029],[108.601,-0.112],[112.902,-0.243],[117.202,-0.416],[121.503,-0.625],[125.803,-0.864],[130.104,-1.127],[134.404,-1.408],[138.705,-1.701],[147.306,-2.299],[151.606,-2.592],[155.907,-2.873],[160.207,-3.136],[164.508,-3.375],[168.808,-3.584],[173.109,-3.757],[177.409,-3.888],[181.71,-3.971],[186.01,-4.0],[199.1,-4.043],[212.19,-4.1562],[225.28,-4.3164],[251.46,-4.6836],[264.55,-4.8438],[277.64,-4.957],[290.73,-5.0],[298.23,-5.0362],[305.73,-5.14],[313.23,-5.3037],[320.73,-5.52],[328.23,-5.7812],[335.73,-6.08],[343.23,-6.4087],[350.73,-6.76],[358.23,-7.1263],[373.23,-7.8738],[380.73,-8.24],[388.23,-8.5912],[395.73,-8.92],[403.23,-9.2188],[410.73,-9.48],[418.23,-9.6962],[425.73,-9.86],[433.23,-9.9638],[440.73,-10.0],[487.854,-10.0],[502.854,-10.056],[517.854,-10.208],[532.854,-10.432],[547.854,-10.704],[577.854,-11.296],[592.854,-11.568],[607.854,-11.792],[622.854,-11.944],[637.854,-12.0],[805.405,-12.0],[810.405,-12.0073],[815.405,-12.028],[820.405,-12.0608],[825.405,-12.104],[830.405,-12.1562],[835.405,-12.216],[840.405,-12.2817],[845.405,-12.352],[850.405,-12.4252],[860.405,-12.5747],[865.405,-12.648],[870.405,-12.7183],[875.405,-12.784],[880.405,-12.8438],[885.405,-12.896],[890.405,-12.9393],[895.405,-12.972],[900.405,-12.9928],[905.405,-13.0],[957.765,-13.0],[962.765,-12.9493],[967.765,-12.804],[972.765,-12.5747],[977.765,-12.272],[982.765,-11.9062],[987.765,-11.488],[992.765,-11.0278],[997.765,-10.536],[1002.765,-10.0233],[1012.765,-8.9767],[1017.765,-8.464],[1022.765,-7.9723],[1027.765,-7.512],[1032.765,-7.0938],[1037.765,-6.728],[1042.765,-6.4253],[1047.765,-6.196],[1052.765,-6.0507],[1057.765,-6.0],[1062.765,-6.0129],[1067.765,-6.0507],[1072.765,-6.1122],[1077.765,-6.196],[1082.765,-6.3008],[1087.765,-6.4253],[1092.765,-6.5681],[1097.765,-6.728],[1102.765,-6.9037],[1107.765,-7.0938],[1112.765,-7.297],[1117.765,-7.512],[1122.765,-7.7375],[1127.765,-7.9722],[1132.765,-8.2148],[1137.765,-8.464],[1142.765,-8.7184],[1147.765,-8.9767],[1152.765,-9.2377],[1162.765,-9.7623],[1167.765,-10.0233],[1172.765,-10.2816],[1177.765,-10.536],[1182.765,-10.7852],[1187.765,-11.0277],[1192.765,-11.2625],[1197.765,-11.488],[1202.765,-11.703],[1207.765,-11.9062],[1212.765,-12.0963],[1217.765,-12.272],[1222.765,-12.4319],[1227.765,-12.5747],[1232.765,-12.6992],[1237.765,-12.804],[1242.765,-12.8878],[1247.765,-12.9493],[1252.765,-12.9871],[1257.765,-13.0],[1262.765,-12.9783],[1267.765,-12.916],[1272.765,-12.8178],[1277.765,-12.688],[1282.765,-12.5312],[1287.765,-12.352],[1292.765,-12.1547],[1297.765,-11.944],[1302.765,-11.7243],[1312.765,-11.2757],[1317.765,-11.056],[1322.765,-10.8453],[1327.765,-10.648],[1332.765,-10.4688],[1337.765,-10.312],[1342.765,-10.1822],[1347.765,-10.084],[1352.765,-10.0217],[1357.765,-10.0],[1545.032,-10.0],[1553.409,-9.9745],[1561.787,-9.9028],[1570.164,-9.792],[1578.542,-9.6492],[1586.919,-9.4815],[1595.297,-9.296],[1603.675,-9.0999],[1612.052,-8.9001],[1620.43,-8.704],[1628.807,-8.5185],[1637.185,-8.3508],[1645.563,-8.208],[1653.94,-8.0972],[1662.318,-8.0255],[1670.695,-8.0],[1674.186,-8.0127],[1677.677,-8.0486],[1681.167,-8.104],[1684.658,-8.1754],[1688.149,-8.2593],[1691.639,-8.352],[1695.13,-8.4501],[1698.621,-8.5499],[1702.111,-8.648],[1705.602,-8.7407],[1709.093,-8.8246],[1712.583,-8.896],[1716.074,-8.9514],[1719.565,-8.9873],[1723.055,-9.0],[1728.291,-9.028],[1733.527,-9.104],[1738.763,-9.216],[1743.999,-9.352],[1754.471,-9.648],[1759.707,-9.784],[1764.943,-9.896],[1770.179,-9.972],[1775.415,-10.0],[1785.415,-10.056],[1795.415,-10.208],[1805.415,-10.432],[1815.415,-10.704],[1835.415,-11.296],[1845.415,-11.568],[1855.415,-11.792],[1865.415,-11.944],[1875.415,-12.0],[1887.082,-11.9739],[1898.748,-11.8981],[1910.415,-11.776],[1922.082,-11.6113],[1933.748,-11.4074],[1945.415,-11.168],[1957.082,-10.8966],[1968.748,-10.5967],[1980.415,-10.272],[1992.082,-9.9259],[2003.748,-9.5621],[2015.415,-9.184],[2027.082,-8.7953],[2038.748,-8.3994],[2062.082,-7.6006],[2073.748,-7.2047],[2085.415,-6.816],[2097.082,-6.4379],[2108.748,-6.0741],[2120.415,-5.728],[2132.082,-5.4033],[2143.748,-5.1034],[2155.415,-4.832],[2167.082,-4.5926],[2178.748,-4.3887],[2190.415,-4.224],[2202.082,-4.1019],[2213.748,-4.0261],[2225.415,-4.0],[2461.035,-4.0],[2470.895,-3.949],[2480.755,-3.8056],[2490.615,-3.584],[2500.475,-3.2984],[2510.335,-2.963],[2520.195,-2.592],[2530.055,-2.1997],[2539.915,-1.8003],[2549.775,-1.408],[2559.635,-1.037],[2569.495,-0.7016],[2579.355,-0.416],[2589.215,-0.1944],[2599.075,-0.051],[2608.935,0.0],[3185.827,0.0]]},
"road/g-track-3": {"copyright":"(C) 2000 C.guionneau","len":2843.093,"segs":[[40.0,0.0],[27.925,-0.025],[150.0,0.0],[76.794,0.025],[20.0,0.0],[125.664,0.0111111],[52.36,-0.02],[143.138,0.0],[78.54,0.02],[78.0,0.0],[122.173,-0.02],[160.0,0.0],[174.533,0.004],[141.372,0.0111111],[235.619,0.00666667],[109.956,-0.0111111],[50.0,0.0],[125.664,0.0111111],[31.416,-0.0333333],[150.0,0.0],[130.9,0.00666667],[52.36,0.01],[52.36,-0.01],[27.9,0.0],[78.54,0.0111111],[5.236,0.0333333],[41.888,0.0166667],[360.757,0.0]],"turn":6.28319,"width":10.0,"z":[[0.0,0.0],[67.925,0.0],[76.675,0.043],[85.425,0.1562],[94.175,0.3164],[111.675,0.6836],[120.425,0.8438],[129.175,0.957],[137.925,1.0],[147.925,1.043],[157.925,1.1562],[167.925,1.3164],[187.925,1.6836],[197.925,1.8438],[207.925,1.957],[217.925,2.0],[314.72,2.0],[325.192,2.1968],[335.664,2.7407],[346.136,3.5625],[356.608,4.5926],[367.08,5.7616],[388.024,8.2384],[398.496,9.4074],[408.968,10.4375],[419.44,11.2593],[429.911,11.8032],[440.383,12.0],[445.619,12.028],[450.855,12.104],[456.091,12.216],[461.327,12.352],[471.799,12.648],[477.035,12.784],[482.271,12.896],[487.507,12.972],[492.743,13.0],[510.636,13.043],[528.528,13.1562],[546.42,13.3164],[582.204,13.6836],[600.097,13.8438],[617.989,13.957],[635.881,14.0],[643.735,14.028],[651.589,14.104],[659.443,14.216],[667.297,14.352],[683.005,14.648],[690.859,14.784],[698.713,14.896],[706.567,14.972],[714.421,15.0],[719.171,15.043],[723.921,15.1562],[728.671,15.3164],[738.171,15.6836],[742.921,15.8438],[747.671,15.957],[752.421,16.0],[755.754,15.9259],[759.087,15.7407],[765.754,15.2593],[769.087,15.0741],[772.421,15.0],[792.421,15.0],[800.057,15.0225],[807.692,15.0859],[815.328,15.1846],[822.964,15.3125],[830.6,15.4639],[838.236,15.6328],[845.871,15.8135],[861.143,16.1865],[868.779,16.3672],[876.415,16.5361],[884.051,16.6875],[891.686,16.8154],[899.322,16.9141],[906.958,16.9775],[914.594,17.0],[920.594,17.084],[926.594,17.312],[932.594,17.648],[938.594,18.056],[950.594,18.944],[956.594,19.352],[962.594,19.688],[968.594,19.916],[974.594,20.0],[1074.594,20.0],[1081.866,19.9313],[1089.138,19.7414],[1096.41,19.4546],[1103.683,19.095],[1110.955,18.687],[1125.499,17.8224],[1132.771,17.4143],[1140.044,17.0548],[1147.316,16.7679],[1154.588,16.578],[1161.86,16.5093],[1170.587,16.4116],[1179.314,16.1463],[1188.04,15.7554],[1196.767,15.2806],[1214.22,14.2474],[1222.947,13.7727],[1231.673,13.3817],[1240.4,13.1164],[1249.127,13.0187],[1260.908,13.156],[1272.689,13.5358],[1284.47,14.1095],[1296.251,14.8287],[1308.032,15.6448],[1331.594,17.3739],[1343.375,18.19],[1355.155,18.9092],[1366.936,19.4829],[1378.717,19.8626],[1390.498,20.0],[1402.279,19.888],[1414.06,19.584],[1425.841,19.136],[1437.622,18.592],[1461.184,17.408],[1472.965,16.864],[1484.746,16.416],[1496.527,16.112],[1508.308,16.0],[1626.118,16.0],[1635.281,15.9606],[1644.444,15.8519],[1653.607,15.6875],[1662.77,15.4815],[1671.933,15.2477],[1690.259,14.7523],[1699.422,14.5185],[1708.585,14.3125],[1717.748,14.1481],[1726.911,14.0394],[1736.074,14.0],[1742.324,13.957],[1748.574,13.8438],[1754.824,13.6836],[1767.324,13.3164],[1773.574,13.1562],[1779.824,13.043],[1786.074,13.0],[1794.451,12.9873],[1802.829,12.9514],[1811.206,12.896],[1819.584,12.8246],[1827.961,12.7407],[1836.339,12.648],[1844.717,12.5499],[1853.094,12.4501],[1861.472,12.352],[1869.849,12.2593],[1878.227,12.1754],[1886.605,12.104],[1894.982,12.0486],[1903.36,12.0127],[1911.737,12.0],[1915.664,11.957],[1919.591,11.8438],[1923.518,11.6836],[1931.372,11.3164],[1935.299,11.1562],[1939.226,11.043],[1943.153,11.0],[1946.903,10.957],[1950.653,10.8438],[1954.403,10.6836],[1961.903,10.3164],[1965.653,10.1562],[1969.403,10.043],[1973.153,10.0],[2053.153,10.0],[2057.153,9.916],[2061.153,9.688],[2065.153,9.352],[2069.153,8.944],[2077.153,8.056],[2081.153,7.648],[2085.153,7.312],[2089.153,7.084],[2093.153,7.0],[2104.062,6.9606],[2114.97,6.8519],[2125.878,6.6875],[2136.786,6.4815],[2147.695,6.2477],[2169.511,5.7523],[2180.42,5.5185],[2191.328,5.3125],[2202.236,5.1481],[2213.145,5.0394],[2224.053,5.0],[2231.533,4.9446],[2239.013,4.8017],[2246.493,4.6064],[2253.973,4.3936],[2261.453,4.1983],[2268.933,4.0554],[2276.413,4.0],[2282.958,3.9141],[2289.503,3.6875],[2296.048,3.3672],[2309.138,2.6328],[2315.683,2.3125],[2322.228,2.0859],[2328.773,2.0],[2482.336,2.0],[2488.67,1.9141],[2495.003,1.6875],[2501.337,1.3672],[2514.003,0.6328],[2520.337,0.3125],[2526.67,0.0859],[2533.003,0.0],[2843.093,0.0]]},
"road/ole-road-1": {"copyright":"(C) 2004 by Christos Dimitrakakis","len":6282.798,"segs":[[500.0,0.0],[17.453,0.01],[15.708,0.0111111],[13.963,0.0125],[12.217,0.0142857],[31.416,0.0166667],[13.963,0.0125],[34.907,0.01],[209.44,-0.01],[69.813,0.005],[104.72,0.00333333],[400.0,0.0],[942.478,0.00333333],[100.0,0.0],[78.54,-0.01],[39.27,0.02],[200.0,0.0],[31.416,-0.0166667],[15.708,-0.0333333],[31.416,-0.0166667],[31.416,-0.00833333],[31.416,0.00833333],[200.0,0.0],[62.832,0.0125],[200.0,0.0],[26.18,-0.02],[52.36,-0.01],[52.36,0.01],[26.18,0.02],[100.0,0.0],[31.416,0.0333333],[314.159,0.00333333],[52.36,-0.01],[52.36,-0.005],[2.618,0.0333333],[62.832,-0.0166667],[400.0,0.0],[196.35,0.004],[125.664,0.0125],[47.124,-0.0166667],[41.888,-0.0125],[41.888,-0.00625],[47.124,0.0166667],[50.0,0.0],[945.211,0.00166185],[50.0,0.0],[17.453,0.005],[159.183,0.0]],"turn":6.28319,"width":10.0,"z":[[0.0,0.0],[500.0,0.0],[517.453,0.1745],[521.38,0.1991],[529.234,0.3071],[533.161,0.3316],[559.341,0.5934],[567.195,0.6425],[582.903,0.8585],[590.757,0.9076],[600.531,1.0053],[601.927,1.0751],[603.323,1.0891],[604.72,1.0332],[613.446,1.0878],[630.9,1.3278],[639.626,1.3823],[649.6,1.3961],[659.573,1.4357],[669.546,1.4983],[679.52,1.5813],[689.493,1.682],[699.466,1.7975],[709.44,1.9253],[719.413,2.0626],[729.386,2.2066],[739.359,2.3548],[749.333,2.5042],[759.306,2.6524],[769.279,2.7964],[779.253,2.9337],[789.226,3.0615],[799.199,3.177],[809.173,3.2777],[819.146,3.3607],[829.119,3.4233],[839.093,3.4629],[849.066,3.4767],[859.039,3.554],[869.012,3.7535],[878.986,4.0262],[888.959,4.3234],[898.932,4.5961],[908.906,4.7956],[918.879,4.873],[928.399,4.9217],[937.919,5.0555],[947.439,5.2553],[956.959,5.5024],[966.479,5.7778],[975.999,6.0626],[985.519,6.3379],[995.039,6.585],[1004.559,6.7848],[1014.079,6.9186],[1023.599,6.9674],[1031.932,7.0322],[1040.265,7.1525],[1048.599,7.2174],[1056.932,7.2544],[1065.265,7.347],[1081.932,7.5877],[1090.265,7.6803],[1098.599,7.7174],[1108.06,7.7381],[1117.522,7.7957],[1126.983,7.8836],[1136.445,7.995],[1145.906,8.1232],[1155.368,8.2615],[1164.83,8.4032],[1174.291,8.5415],[1183.753,8.6697],[1193.214,8.7811],[1202.676,8.869],[1212.137,8.9266],[1221.599,8.9474],[1222.099,8.9974],[1223.099,9.0074],[1223.599,8.9624],[1233.123,8.9755],[1242.646,9.0133],[1252.17,9.0731],[1261.694,9.1524],[1271.218,9.2485],[1280.742,9.3589],[1290.265,9.4809],[1299.789,9.612],[1309.313,9.7495],[1318.837,9.891],[1328.361,10.0337],[1337.884,10.1752],[1347.408,10.3127],[1356.932,10.4438],[1366.456,10.5659],[1375.98,10.6762],[1385.504,10.7723],[1395.027,10.8516],[1404.551,10.9114],[1414.075,10.9492],[1423.599,10.9624],[1433.478,10.9679],[1443.357,10.9842],[1453.236,11.0108],[1463.116,11.0473],[1472.995,11.0934],[1482.874,11.1485],[1492.753,11.2122],[1502.633,11.2842],[1512.512,11.364],[1522.391,11.4512],[1532.27,11.5454],[1542.149,11.6461],[1552.029,11.7529],[1561.908,11.8654],[1571.787,11.9832],[1581.666,12.1058],[1591.546,12.2329],[1601.425,12.3639],[1611.304,12.4986],[1621.183,12.6364],[1631.062,12.777],[1640.942,12.9199],[1650.821,13.0647],[1660.7,13.211],[1670.579,13.3583],[1680.459,13.5063],[1690.338,13.6544],[1700.217,13.8024],[1710.096,13.9497],[1719.975,14.096],[1729.855,14.2408],[1739.734,14.3837],[1749.613,14.5243],[1759.492,14.6621],[1769.372,14.7968],[1779.251,14.9278],[1789.13,15.0549],[1799.009,15.1775],[1808.888,15.2953],[1818.768,15.4078],[1828.647,15.5146],[1838.526,15.6153],[1848.405,15.7095],[1858.285,15.7967],[1868.164,15.8765],[1878.043,15.9485],[1887.922,16.0122],[1897.801,16.0673],[1907.681,16.1134],[1917.56,16.1499],[1927.439,16.1765],[1937.318,16.1928],[1947.198,16.1983],[1957.171,16.2054],[1967.144,16.2259],[1977.117,16.2594],[1987.091,16.3051],[1997.064,16.3623],[2007.037,16.4304],[2017.011,16.5086],[2026.984,16.5964],[2036.957,16.6929],[2046.931,16.7976],[2056.904,16.9098],[2066.877,17.0288],[2076.851,17.1538],[2086.824,17.2843],[2096.797,17.4196],[2106.771,17.5589],[2116.744,17.7016],[2126.717,17.847],[2136.69,17.9944],[2146.664,18.1433],[2166.61,18.4422],[2176.584,18.591],[2186.557,18.7385],[2196.53,18.8839],[2206.504,19.0266],[2216.477,19.1659],[2226.45,19.3011],[2236.424,19.4316],[2246.397,19.5567],[2256.37,19.6757],[2266.343,19.7878],[2276.317,19.8925],[2286.29,19.9891],[2296.263,20.0769],[2306.237,20.1551],[2316.21,20.2232],[2326.183,20.2804],[2336.157,20.3261],[2346.13,20.3595],[2356.103,20.3801],[2366.077,20.3871],[2370.452,20.4623],[2374.827,20.6606],[2379.202,20.9408],[2387.952,21.5834],[2392.327,21.8637],[2396.702,22.0619],[2401.077,22.1371],[2409.41,22.3223],[2417.743,22.7853],[2434.41,23.989],[2442.743,24.4519],[2451.077,24.6371],[2466.077,25.3871],[2475.894,25.5559],[2485.712,26.0007],[2495.529,26.6297],[2515.164,28.0716],[2524.981,28.7005],[2534.799,29.1454],[2544.616,29.3141],[2554.434,29.6209],[2574.069,30.9708],[2583.886,31.2776],[2593.886,31.4776],[2602.22,31.6628],[2610.553,32.1258],[2627.22,33.3295],[2635.553,33.7924],[2643.886,33.9776],[2652.886,34.028],[2661.886,34.1648],[2670.886,34.3664],[2679.886,34.6112],[2697.886,35.144],[2706.886,35.3888],[2715.886,35.5904],[2724.886,35.7272],[2733.886,35.7776],[2742.22,35.8517],[2750.553,36.0369],[2767.22,36.5184],[2775.553,36.7035],[2783.886,36.7776],[2791.74,36.8758],[2807.448,37.3078],[2815.302,37.4059],[2831.01,37.7201],[2838.864,37.8183],[2854.572,38.2502],[2870.28,38.4466],[2885.988,38.8786],[2901.696,39.0749],[2917.404,39.5069],[2925.258,39.6051],[2934.782,39.6709],[2944.306,39.8599],[2953.829,40.159],[2963.353,40.5553],[2972.877,41.0358],[2982.401,41.5876],[2991.925,42.1976],[3001.448,42.8531],[3010.972,43.5409],[3020.496,44.2482],[3030.02,44.9619],[3039.544,45.6692],[3049.067,46.357],[3058.591,47.0125],[3068.115,47.6225],[3077.639,48.1743],[3087.163,48.6548],[3096.687,49.0511],[3106.21,49.3502],[3115.734,49.5392],[3125.258,49.6051],[3134.234,49.7791],[3143.21,50.2279],[3152.186,50.8415],[3161.162,51.5102],[3170.138,52.1238],[3179.114,52.5726],[3188.09,52.7466],[3197.181,52.9796],[3206.272,53.6182],[3215.363,54.5723],[3224.453,55.7519],[3233.544,57.0667],[3242.635,58.4266],[3251.726,59.7414],[3260.817,60.9209],[3269.908,61.8751],[3278.999,62.5137],[3297.181,62.9796],[3306.272,63.6182],[3315.363,64.5723],[3324.453,65.7519],[3333.544,67.0667],[3342.635,68.4266],[3351.726,69.7414],[3360.817,70.9209],[3369.908,71.8751],[3378.999,72.5137],[3388.09,72.7466],[3389.96,72.7848],[3391.83,72.8917],[3393.7,73.0558],[3395.57,73.2657],[3397.44,73.5099],[3399.31,73.7771],[3403.05,74.3342],[3404.92,74.6014],[3406.79,74.8456],[3408.66,75.0555],[3410.53,75.2196],[3412.4,75.3265],[3414.27,75.3646],[3422.996,75.7525],[3431.723,76.7221],[3449.176,79.2431],[3457.903,80.2128],[3475.356,80.9885],[3484.083,81.9581],[3501.536,84.4791],[3510.263,85.4488],[3518.99,85.8366],[3527.716,86.5154],[3536.443,87.7759],[3545.169,88.4546],[3549.931,88.481],[3554.693,88.5565],[3559.455,88.6762],[3564.217,88.8347],[3568.979,89.0269],[3573.741,89.2476],[3578.503,89.4916],[3583.265,89.7538],[3588.027,90.029],[3592.788,90.3119],[3597.55,90.5974],[3602.312,90.8803],[3607.074,91.1554],[3611.836,91.4176],[3616.598,91.6616],[3621.36,91.8823],[3626.122,92.0745],[3630.884,92.233],[3635.646,92.3527],[3640.408,92.4283],[3645.169,92.4546],[3653.023,92.651],[3668.731,93.5149],[3676.585,93.7112],[3686.403,93.7022],[3696.22,93.676],[3706.038,93.6336],[3715.855,93.5763],[3725.673,93.5051],[3735.49,93.4213],[3745.308,93.326],[3755.125,93.2204],[3764.943,93.1055],[3774.76,92.9826],[3784.578,92.8528],[3794.395,92.7172],[3804.213,92.5771],[3814.03,92.4334],[3823.848,92.2875],[3843.482,91.9934],[3853.3,91.8475],[3863.117,91.7038],[3872.935,91.5637],[3882.752,91.4281],[3892.57,91.2983],[3902.387,91.1754],[3912.205,91.0605],[3922.022,90.9549],[3931.84,90.8596],[3941.657,90.7758],[3951.475,90.7046],[3961.292,90.6473],[3971.11,90.6049],[3980.927,90.5787],[3990.745,90.5697],[3999.471,90.6084],[4008.198,90.7054],[4025.651,90.9575],[4034.378,91.0545],[4043.105,91.0933],[4051.831,91.0351],[4060.558,90.8896],[4078.011,90.5115],[4086.738,90.366],[4095.464,90.3079],[4098.082,90.2686],[4106.809,90.4383],[4115.536,90.7534],[4124.262,90.9231],[4133.425,91.0663],[4151.751,91.6962],[4160.914,91.8394],[4170.289,91.8057],[4179.664,91.7105],[4189.039,91.5625],[4198.414,91.3706],[4207.789,91.1436],[4217.164,90.8902],[4226.539,90.6192],[4245.289,90.0596],[4254.664,89.7886],[4264.039,89.5352],[4273.414,89.3081],[4282.789,89.1162],[4292.164,88.9683],[4301.539,88.8731],[4310.914,88.8394],[4320.914,88.6394],[4329.248,88.5653],[4337.581,88.3801],[4354.248,87.8986],[4362.581,87.7135],[4370.914,87.6394],[4380.414,87.6118],[4389.914,87.533],[4399.414,87.4085],[4408.914,87.2442],[4418.414,87.0456],[4427.914,86.8186],[4437.414,86.5687],[4446.914,86.3018],[4456.414,86.0234],[4475.414,85.4553],[4484.914,85.177],[4494.414,84.91],[4503.914,84.6602],[4513.414,84.4331],[4522.914,84.2346],[4532.414,84.0702],[4541.914,83.9458],[4551.414,83.8669],[4560.914,83.8394],[4565.823,83.8285],[4570.732,83.7967],[4575.64,83.7449],[4580.549,83.6744],[4585.458,83.5863],[4590.367,83.4815],[4595.275,83.3613],[4600.184,83.2268],[4605.093,83.079],[4610.002,82.919],[4614.91,82.748],[4619.819,82.567],[4624.728,82.3773],[4629.637,82.1797],[4634.545,81.9756],[4639.454,81.7659],[4644.363,81.5518],[4649.272,81.3345],[4654.18,81.1148],[4663.998,80.6734],[4668.906,80.4538],[4673.815,80.2364],[4678.724,80.0223],[4683.633,79.8127],[4688.541,79.6085],[4693.45,79.411],[4698.359,79.2212],[4703.268,79.0403],[4708.176,78.8693],[4713.085,78.7093],[4717.994,78.5615],[4722.903,78.4269],[4727.811,78.3067],[4732.72,78.202],[4737.629,78.1138],[4742.538,78.0433],[4747.446,77.9916],[4752.355,77.9598],[4757.264,77.9489],[4766.93,77.8854],[4776.597,77.7087],[4786.263,77.4393],[4795.93,77.0978],[4805.596,76.7048],[4815.262,76.281],[4824.929,75.8469],[4834.595,75.423],[4844.262,75.0301],[4853.928,74.6886],[4863.595,74.4192],[4873.261,74.2425],[4882.927,74.179],[4892.352,74.032],[4901.777,73.6814],[4911.202,73.2629],[4920.627,72.9123],[4938.429,72.6346],[4946.807,72.3229],[4955.184,71.951],[4963.562,71.6393],[4980.317,71.3779],[4988.694,71.0663],[4997.072,70.6943],[5005.45,70.3827],[5023.252,70.105],[5032.677,69.7544],[5042.102,69.3359],[5051.526,68.9853],[5060.951,68.8383],[5110.951,68.8383],[5120.901,68.8156],[5130.85,68.748],[5140.8,68.6367],[5150.749,68.4824],[5160.699,68.2863],[5170.649,68.0492],[5180.598,67.7721],[5190.548,67.456],[5200.497,67.1019],[5210.447,66.7106],[5220.397,66.2832],[5230.346,65.8207],[5240.296,65.3239],[5250.245,64.7939],[5260.195,64.2317],[5270.145,63.6381],[5280.094,63.0141],[5290.044,62.3608],[5299.993,61.6791],[5309.943,60.9699],[5319.892,60.2342],[5329.842,59.473],[5339.792,58.6872],[5349.741,57.8778],[5359.691,57.0457],[5369.64,56.192],[5379.59,55.3176],[5389.54,54.4234],[5399.489,53.5104],[5409.439,52.5796],[5419.388,51.632],[5429.338,50.6684],[5439.288,49.6899],[5449.237,48.6975],[5459.187,47.692],[5469.136,46.6745],[5479.086,45.6459],[5489.035,44.6072],[5498.985,43.5593],[5508.935,42.5033],[5518.884,41.44],[5528.834,40.3705],[5538.783,39.2956],[5548.733,38.2165],[5558.683,37.1339],[5568.632,36.049],[5578.582,34.9626],[5588.531,33.8757],[5598.481,32.7893],[5608.431,31.7043],[5618.38,30.6218],[5628.33,29.5426],[5638.279,28.4678],[5648.229,27.3983],[5658.178,26.335],[5668.128,25.2789],[5678.078,24.2311],[5688.027,23.1924],[5697.977,22.1638],[5707.926,21.1463],[5717.876,20.1408],[5727.826,19.1483],[5737.775,18.1699],[5747.725,17.2063],[5757.674,16.2586],[5767.624,15.3278],[5777.574,14.4149],[5787.523,13.5207],[5797.473,12.6463],[5807.422,11.7925],[5817.372,10.9605],[5827.322,10.1511],[5837.271,9.3653],[5847.221,8.6041],[5857.17,7.8684],[5867.12,7.1592],[5877.069,6.4774],[5887.019,5.8241],[5896.969,5.2002],[5906.918,4.6066],[5916.868,4.0443],[5926.817,3.5144],[5936.767,3.0176],[5946.717,2.5551],[5956.666,2.1277],[5966.616,1.7364],[5976.565,1.3823],[5986.515,1.0662],[5996.465,0.7891],[6006.414,0.552],[6016.364,0.3558],[6026.313,0.2016],[6036.263,0.0902],[6046.212,0.0227],[6056.162,0.0],[6282.798,0.0]]},
"road/ruudskogen": {"copyright":"(C) 2005 by Charalampos Alexopoulos","len":3274.203,"segs":[[120.0,0.0],[65.45,0.00133333],[74.176,-0.00117647],[3.909,0.02],[3.909,0.0202381],[3.909,0.0204819],[3.909,0.0207317],[3.909,0.0209877],[3.909,0.02125],[3.909,0.021519],[3.909,0.0217949],[3.909,0.0220779],[3.909,0.0223684],[3.909,0.0226667],[3.909,0.022973],[3.909,0.0232877],[3.909,0.0236111],[3.909,0.0239437],[3.909,0.0242857],[3.909,0.0246377],[3.909,0.025],[3.778,0.027027],[3.778,0.0268817],[3.778,0.026738],[3.778,0.0265957],[3.778,0.026455],[3.778,0.0263158],[3.778,0.026178],[3.778,0.0260417],[3.778,0.0259067],[3.778,0.0257732],[3.778,0.025641],[3.778,0.0255102],[3.778,0.0253807],[3.778,0.0252525],[3.778,0.0251256],[3.778,0.025],[3.541,-0.0037037],[3.541,-0.00381426],[3.541,-0.00393162],[3.541,-0.00405644],[3.541,-0.00418944],[3.541,-0.00433145],[3.541,-0.00448343],[3.541,-0.00464646],[3.541,-0.0048218],[3.541,-0.00501089],[3.541,-0.00521542],[3.541,-0.00543735],[3.541,-0.00567901],[3.541,-0.00594315],[3.541,-0.00623306],[3.541,-0.00655271],[3.541,-0.00690691],[3.541,-0.00730159],[3.541,-0.00774411],[3.541,-0.00824373],[3.541,-0.00881226],[3.541,-0.00946502],[3.541,-0.0102222],[3.541,-0.0111111],[47.124,-0.0222222],[25.0,0.0],[3.761,-0.0222222],[3.761,-0.021164],[3.761,-0.020202],[3.761,-0.0193237],[3.761,-0.0185185],[3.761,-0.0177778],[3.761,-0.017094],[3.761,-0.0164609],[3.761,-0.015873],[3.761,-0.0153257],[3.761,-0.0148148],[3.761,-0.0143369],[3.761,-0.0138889],[3.761,-0.013468],[3.761,-0.0130719],[3.761,-0.0126984],[3.761,-0.0123457],[3.761,-0.012012],[3.761,-0.0116959],[3.761,-0.011396],[3.761,-0.0111111],[3.74,-0.00526316],[3.74,-0.0050885],[3.74,-0.00492505],[3.74,-0.00477178],[3.74,-0.00462777],[3.74,-0.00449219],[3.74,-0.00436433],[3.74,-0.00424354],[3.74,-0.00412926],[3.74,-0.00402098],[3.74,-0.00391823],[3.74,-0.0038206],[3.74,-0.00372771],[3.74,-0.00363924],[3.74,-0.00355487],[3.74,-0.00347432],[3.74,-0.00339734],[3.74,-0.0033237],[3.74,-0.00325318],[3.74,-0.0031856],[3.74,-0.00312076],[3.74,-0.00305851],[3.74,-0.0029987],[3.74,-0.00294118],[43.5,0.0],[3.849,-0.00133333],[3.849,-0.00133739],[3.849,-0.00134146],[3.849,-0.00134557],[3.849,-0.00134969],[3.849,-0.00135385],[3.849,-0.00135802],[3.849,-0.00136223],[3.849,-0.00136646],[3.849,-0.00137072],[3.849,-0.001375],[3.849,-0.00137931],[3.849,-0.00138365],[3.849,-0.00138801],[3.849,-0.00139241],[3.849,-0.00139683],[3.849,-0.00140127],[3.849,-0.00140575],[3.849,-0.00141026],[3.849,-0.00141479],[3.849,-0.00141935],[3.849,-0.00142395],[3.849,-0.00142857],[160.0,0.0],[26.18,-0.00666667],[3.775,-0.004],[3.775,-0.00421053],[3.775,-0.00444444],[3.775,-0.00470588],[3.775,-0.005],[3.775,-0.00533333],[3.775,-0.00571429],[3.775,-0.00615385],[3.775,-0.00666667],[3.945,-0.0142857],[3.945,-0.0137931],[3.945,-0.0133333],[3.945,-0.0129032],[3.945,-0.0125],[3.945,-0.0121212],[3.945,-0.0117647],[3.945,-0.0114286],[3.945,-0.0111111],[3.945,-0.0108108],[3.945,-0.0105263],[3.945,-0.0102564],[3.945,-0.01],[3.877,-0.00769231],[3.877,-0.00754717],[3.877,-0.00740741],[3.877,-0.00727273],[3.877,-0.00714286],[3.877,-0.00701754],[3.877,-0.00689655],[3.877,-0.00677966],[3.877,-0.00666667],[3.877,-0.00655738],[3.877,-0.00645161],[3.877,-0.00634921],[3.877,-0.00625],[3.78,0.00833333],[3.78,0.00813835],[3.78,0.00795229],[3.78,0.00777454],[3.78,0.00760456],[3.78,0.00744186],[3.78,0.00728597],[3.78,0.00713649],[3.78,0.00699301],[3.78,0.00685518],[3.78,0.00672269],[3.78,0.00659522],[3.78,0.00647249],[3.78,0.00635425],[3.78,0.00624025],[3.78,0.00613027],[3.78,0.0060241],[20.0,0.0],[3.868,-0.003125],[3.868,-0.00317919],[3.868,-0.00323529],[3.868,-0.00329341],[3.868,-0.00335366],[3.868,-0.00341615],[3.868,-0.00348101],[3.868,-0.00354839],[3.868,-0.00361842],[3.868,-0.00369128],[3.868,-0.00376712],[3.868,-0.00384615],[3.868,-0.00392857],[3.868,-0.0040146],[3.868,-0.00410448],[3.868,-0.00419847],[3.868,-0.00429687],[3.868,-0.0044],[3.868,-0.0045082],[3.868,-0.00462185],[3.868,-0.00474138],[3.868,-0.00486726],[3.868,-0.005],[3.857,-0.00285714],[3.857,-0.00282609],[3.857,-0.0027957],[3.857,-0.00276596],[3.857,-0.00273684],[3.857,-0.00270833],[3.857,-0.00268041],[3.857,-0.00265306],[3.857,-0.00262626],[3.857,-0.0026],[3.857,-0.00257426],[3.857,-0.00254902],[3.857,-0.00252427],[3.857,-0.0025],[3.857,-0.00247619],[3.857,-0.00245283],[3.857,-0.00242991],[3.857,-0.00240741],[3.857,-0.00238532],[3.857,-0.00236364],[3.857,-0.00234234],[3.857,-0.00232143],[3.857,-0.00230088],[3.857,-0.0022807],[3.857,-0.00226087],[3.857,-0.00224138],[3.857,-0.00222222],[28.798,-0.00909091],[70.686,-0.0111111],[3.842,-0.0142857],[3.842,-0.0132075],[3.842,-0.0122807],[3.842,-0.0114754],[3.842,-0.0107692],[3.842,-0.0101449],[3.842,-0.00958904],[3.842,-0.00909091],[34.907,-0.004],[60.0,0.0],[3.689,-0.00105263],[3.689,-0.00107317],[3.689,-0.00109453],[3.689,-0.00111675],[3.689,-0.0011399],[3.689,-0.00116402],[3.689,-0.00118919],[3.689,-0.00121547],[3.689,-0.00124294],[3.689,-0.00127168],[3.689,-0.00130178],[3.689,-0.00133333],[80.0,0.0],[3.982,0.00117647],[3.982,0.0012],[3.982,0.00122449],[3.982,0.00125],[3.982,0.0012766],[3.982,0.00130435],[3.982,0.00133333],[50.0,0.0],[3.87,0.02],[3.87,0.0195918],[3.87,0.0192],[3.87,0.0188235],[3.87,0.0184615],[3.87,0.0181132],[3.87,0.0177778],[3.87,0.0174545],[3.87,0.0171429],[3.87,0.0168421],[3.87,0.0165517],[3.87,0.0162712],[3.87,0.016],[3.87,0.0157377],[3.87,0.0154839],[3.87,0.0152381],[3.87,0.015],[3.87,0.0147692],[3.87,0.0145455],[3.87,0.0143284],[3.87,0.0141176],[3.87,0.013913],[3.87,0.0137143],[3.87,0.0135211],[3.87,0.0133333],[15.0,0.0],[3.902,-0.0133333],[3.902,-0.0134078],[3.902,-0.0134831],[3.902,-0.0135593],[3.902,-0.0136364],[3.902,-0.0137143],[3.902,-0.0137931],[3.902,-0.0138728],[3.902,-0.0139535],[3.902,-0.0140351],[3.902,-0.0141176],[3.902,-0.0142012],[3.902,-0.0142857],[3.902,-0.0143713],[3.902,-0.0144578],[3.902,-0.0145455],[3.902,-0.0146341],[3.902,-0.0147239],[3.902,-0.0148148],[3.902,-0.0149068],[3.902,-0.015],[3.902,-0.0150943],[3.902,-0.0151899],[3.902,-0.0152866],[3.902,-0.0153846],[3.624,-0.01],[3.624,-0.00970874],[3.624,-0.00943396],[3.624,-0.00917431],[3.624,-0.00892857],[3.624,-0.00869565],[3.624,-0.00847458],[3.624,-0.00826446],[3.624,-0.00806452],[3.624,-0.00787402],[3.624,-0.00769231],[3.902,0.005],[3.902,0.0047619],[3.902,0.00454545],[3.902,0.00434783],[3.902,0.00416667],[3.902,0.004],[3.902,0.00384615],[3.902,0.0037037],[3.902,0.00357143],[3.902,0.00344828],[3.902,0.00333333],[160.0,0.0],[47.124,0.00222222],[40.0,0.0],[3.46,-0.00105263],[3.46,-0.00109325],[3.46,-0.00113712],[3.46,-0.00118467],[3.46,-0.00123636],[3.46,-0.00129278],[3.46,-0.00135458],[3.46,-0.00142259],[3.46,-0.0014978],[3.46,-0.0015814],[3.46,-0.00167488],[3.46,-0.0017801],[3.46,-0.00189944],[3.46,-0.00203593],[3.46,-0.00219355],[3.46,-0.00237762],[3.46,-0.00259542],[3.46,-0.00285714],[40.0,0.0],[3.868,-0.003125],[3.868,-0.00317919],[3.868,-0.00323529],[3.868,-0.00329341],[3.868,-0.00335366],[3.868,-0.00341615],[3.868,-0.00348101],[3.868,-0.00354839],[3.868,-0.00361842],[3.868,-0.00369128],[3.868,-0.00376712],[3.868,-0.00384615],[3.868,-0.00392857],[3.868,-0.0040146],[3.868,-0.00410448],[3.868,-0.00419847],[3.868,-0.00429687],[3.868,-0.0044],[3.868,-0.0045082],[3.868,-0.00462185],[3.868,-0.00474138],[3.868,-0.00486726],[3.868,-0.005],[3.787,-0.00588235],[3.787,-0.00617978],[3.787,-0.00650888],[3.787,-0.006875],[3.787,-0.00728477],[3.787,-0.00774648],[3.787,-0.00827068],[3.787,-0.00887097],[3.787,-0.00956522],[3.787,-0.0103774],[3.787,-0.0113402],[3.787,-0.0125],[3.789,-0.00909091],[3.789,-0.00883117],[3.789,-0.00858586],[3.789,-0.00835381],[3.789,-0.00813397],[3.789,-0.00792541],[3.789,-0.00772727],[3.789,-0.0075388],[3.789,-0.00735931],[3.789,-0.00718816],[3.789,-0.00702479],[3.789,-0.00686869],[3.789,-0.00671937],[3.789,-0.0065764],[3.789,-0.00643939],[3.789,-0.00630798],[3.789,-0.00618182],[3.789,-0.00606061],[3.789,-0.00594406],[3.789,-0.0058319],[3.789,-0.00572391],[3.789,-0.00561983],[3.789,-0.00551948],[3.789,-0.00542265],[3.789,-0.00532915],[3.789,-0.00523883],[3.789,-0.00515152],[3.789,-0.00506706],[3.789,-0.00498534],[3.789,-0.0049062],[3.789,-0.00482955],[3.789,-0.00475524],[3.789,-0.0046832],[3.789,-0.0046133],[3.789,-0.00454545],[60.0,0.0],[3.909,-0.00333333],[3.909,-0.00336257],[3.909,-0.00339233],[3.909,-0.00342262],[3.909,-0.00345345],[3.909,-0.00348485],[3.909,-0.00351682],[3.909,-0.00354938],[3.909,-0.00358255],[3.909,-0.00361635],[3.909,-0.00365079],[3.909,-0.0036859],[3.909,-0.00372168],[3.909,-0.00375817],[3.909,-0.00379538],[3.909,-0.00383333],[3.909,-0.00387205],[3.909,-0.00391156],[3.909,-0.00395189],[3.909,-0.00399306],[3.909,-0.00403509],[3.909,-0.00407801],[3.909,-0.00412186],[3.909,-0.00416667],[3.759,-0.00555556],[3.759,-0.00572391],[3.759,-0.00590278],[3.759,-0.00609319],[3.759,-0.0062963],[3.759,-0.00651341],[3.759,-0.00674603],[3.759,-0.00699588],[3.759,-0.00726496],[3.759,-0.00755556],[3.759,-0.00787037],[3.759,-0.00821256],[3.759,-0.00858586],[3.759,-0.00899471],[3.759,-0.00944444],[3.759,-0.00994152],[3.759,-0.0104938],[3.759,-0.0111111],[3.743,-0.01],[3.743,-0.00930233],[3.743,-0.00869565],[3.743,-0.00816327],[3.743,-0.00769231],[3.743,-0.00727273],[3.743,-0.00689655],[3.743,-0.00655738],[3.743,-0.00625],[3.743,-0.00597015],[3.743,-0.00571429],[3.743,-0.00547945],[3.743,-0.00526316],[3.667,-0.00389105],[3.667,-0.0039834],[3.667,-0.00408024],[3.667,-0.00418191],[3.667,-0.00428878],[3.667,-0.00440125],[3.667,-0.00451977],[3.667,-0.00464486],[3.667,-0.00477707],[3.667,-0.00491703],[3.667,-0.00506543],[3.667,-0.00522307],[3.667,-0.00539084],[3.667,-0.00556974],[3.667,-0.00576092],[3.667,-0.0059657],[3.667,-0.00618557],[3.667,-0.00642226],[3.667,-0.0066778],[3.667,-0.00695451],[3.667,-0.00725514],[3.667,-0.00758294],[3.667,-0.00794176],[3.667,-0.00833623],[3.667,-0.00877193],[3.804,0.00297619],[3.804,0.00298762],[3.804,0.00299914],[3.804,0.00301075],[3.804,0.00302245],[3.804,0.00303424],[3.804,0.00304613],[3.804,0.0030581],[3.804,0.00307018],[3.804,0.00308234],[3.804,0.00309461],[3.804,0.00310697],[3.804,0.00311943],[3.804,0.00313199],[3.804,0.00314465],[72.0,0.0]],"turn":-6.28319,"width":11.0,"z":[[0.0,-20.0],[9.231,-20.0068],[18.462,-20.0262],[27.692,-20.0565],[36.923,-20.0961],[46.154,-20.1434],[55.385,-20.1966],[64.615,-20.2543],[73.846,-20.3146],[83.077,-20.3761],[92.308,-20.437],[101.538,-20.4957],[110.769,-20.5506],[120.0,-20.6],[123.85,-20.6258],[127.7,-20.6641],[131.55,-20.7135],[135.4,-20.7729],[139.25,-20.8411],[143.1,-20.9169],[146.95,-20.9991],[150.8,-21.0865],[154.65,-21.1779],[158.5,-21.2721],[162.35,-21.3679],[166.2,-21.464],[170.05,-21.5594],[173.9,-21.6528],[177.75,-21.743],[181.6,-21.8288],[185.45,-21.909],[189.354,-21.9711],[193.258,-22.0029],[197.162,-22.007],[201.066,-21.986],[204.97,-21.9425],[208.874,-21.8791],[212.778,-21.7985],[216.682,-21.7031],[220.586,-21.5956],[224.49,-21.4786],[228.394,-21.3546],[232.298,-21.2264],[236.202,-21.0964],[240.106,-20.9673],[244.01,-20.8416],[247.914,-20.722],[251.818,-20.611],[255.722,-20.5113],[259.626,-20.4255],[263.535,-20.2967],[267.444,-20.0764],[271.353,-19.7775],[275.262,-19.4132],[279.171,-18.9965],[283.08,-18.5405],[286.988,-18.0584],[294.806,-17.0679],[298.715,-16.5857],[302.624,-16.1298],[306.533,-15.7131],[310.442,-15.3487],[314.35,-15.0499],[318.259,-14.8295],[322.168,-14.7008],[326.077,-14.6768],[329.986,-14.7706],[333.763,-14.9309],[337.541,-15.1084],[341.319,-15.3012],[345.096,-15.5076],[348.874,-15.7259],[352.651,-15.9541],[356.429,-16.1907],[360.206,-16.4337],[363.984,-16.6814],[367.761,-16.9321],[371.539,-17.184],[375.317,-17.4353],[379.094,-17.6842],[382.872,-17.929],[386.649,-18.1679],[390.427,-18.3991],[393.968,-18.5963],[397.509,-18.7198],[401.051,-18.7747],[404.592,-18.7657],[408.133,-18.6978],[411.674,-18.5759],[415.216,-18.4049],[418.757,-18.1897],[422.298,-17.9353],[425.839,-17.6465],[429.381,-17.3282],[432.922,-16.9854],[436.463,-16.623],[440.004,-16.2458],[443.546,-15.8589],[450.628,-15.0751],[454.169,-14.6881],[457.711,-14.311],[461.252,-13.9486],[464.793,-13.6058],[468.334,-13.2875],[471.876,-12.9987],[475.417,-12.7443],[547.541,-8.4168],[551.302,-8.1922],[555.064,-7.9883],[558.825,-7.8037],[562.587,-7.6368],[566.348,-7.4858],[570.109,-7.3493],[573.871,-7.2257],[577.632,-7.1132],[581.394,-7.0103],[585.155,-6.9155],[588.917,-6.8271],[592.678,-6.7435],[596.44,-6.6631],[603.963,-6.5054],[607.724,-6.425],[611.486,-6.3414],[615.247,-6.253],[619.009,-6.1582],[622.77,-6.0553],[626.531,-5.9428],[630.271,-5.8398],[634.011,-5.7608],[637.751,-5.7044],[641.49,-5.6688],[645.23,-5.6524],[648.97,-5.6538],[652.709,-5.6712],[656.449,-5.703],[660.189,-5.7477],[663.929,-5.8037],[667.668,-5.8692],[671.408,-5.9428],[675.148,-6.0229],[678.887,-6.1077],[682.627,-6.1958],[690.106,-6.3751],[693.846,-6.4632],[697.586,-6.548],[701.326,-6.628],[705.065,-6.7016],[708.805,-6.7672],[712.545,-6.8232],[716.284,-6.8679],[759.784,-7.3029],[763.634,-7.3446],[767.483,-7.3927],[771.333,-7.4466],[775.182,-7.5058],[779.032,-7.57],[782.881,-7.6388],[786.73,-7.7116],[790.58,-7.788],[794.429,-7.8676],[798.279,-7.95],[802.128,-8.0348],[805.978,-8.1214],[809.827,-8.2095],[813.677,-8.2986],[817.526,-8.3883],[821.375,-8.4781],[825.225,-8.5677],[829.074,-8.6565],[832.924,-8.7441],[836.773,-8.8302],[840.623,-8.9142],[844.472,-8.9957],[848.322,-9.0744],[948.322,-11.0744],[952.072,-11.156],[955.822,-11.249],[959.572,-11.3508],[963.322,-11.4587],[967.072,-11.5702],[970.822,-11.6826],[974.572,-11.7932],[978.322,-11.8994],[982.072,-11.9985],[985.822,-12.088],[989.572,-12.1652],[993.322,-12.2275],[997.072,-12.2722],[1000.822,-12.2966],[1004.572,-12.2982],[1008.322,-12.2744],[1012.062,-12.2515],[1015.802,-12.2515],[1019.542,-12.2652],[1023.282,-12.2835],[1027.022,-12.2973],[1030.761,-12.2973],[1034.501,-12.2744],[1038.277,-12.2112],[1042.052,-12.1049],[1045.828,-11.9641],[1049.603,-11.7975],[1053.378,-11.6136],[1060.929,-11.2286],[1064.705,-11.0447],[1068.48,-10.8781],[1072.425,-10.7302],[1076.371,-10.604],[1080.316,-10.4967],[1084.261,-10.4054],[1088.206,-10.3274],[1092.152,-10.2598],[1096.097,-10.1998],[1100.042,-10.1445],[1103.988,-10.0911],[1107.933,-10.0367],[1111.878,-9.9786],[1115.823,-9.9138],[1119.769,-9.8396],[1123.646,-9.7848],[1127.523,-9.7724],[1131.4,-9.7968],[1135.277,-9.8525],[1139.155,-9.9341],[1143.032,-10.0359],[1146.909,-10.1525],[1150.786,-10.2783],[1154.663,-10.4078],[1158.54,-10.5354],[1162.418,-10.6556],[1166.295,-10.763],[1170.172,-10.8519],[1173.952,-10.9413],[1177.732,-11.0553],[1181.511,-11.1915],[1185.291,-11.3475],[1189.071,-11.5209],[1192.851,-11.7094],[1196.631,-11.9106],[1200.41,-12.122],[1204.19,-12.3414],[1207.97,-12.5663],[1211.75,-12.7944],[1215.53,-13.0233],[1219.31,-13.2506],[1223.089,-13.474],[1226.869,-13.691],[1230.649,-13.8993],[1234.429,-14.0965],[1254.429,-15.0965],[1343.401,-19.6343],[1347.257,-19.8198],[1351.114,-19.989],[1354.97,-20.1429],[1358.827,-20.2824],[1362.684,-20.4085],[1366.54,-20.5221],[1370.397,-20.6242],[1374.254,-20.7159],[1378.11,-20.7979],[1381.967,-20.8713],[1385.824,-20.9371],[1389.68,-20.9961],[1393.537,-21.0494],[1397.394,-21.098],[1401.25,-21.1427],[1405.107,-21.1845],[1408.964,-21.2244],[1416.677,-21.3023],[1420.534,-21.3422],[1424.39,-21.384],[1428.247,-21.4287],[1432.104,-21.4772],[1435.96,-21.5305],[1439.817,-21.5896],[1443.674,-21.6553],[1447.53,-21.7287],[1451.13,-21.7923],[1454.73,-21.8412],[1458.329,-21.8789],[1461.929,-21.9087],[1465.529,-21.934],[1469.129,-21.9582],[1472.728,-21.9847],[1476.328,-22.0167],[1480.255,-22.0475],[1484.182,-22.0623],[1488.109,-22.0625],[1492.036,-22.0497],[1495.963,-22.0252],[1499.89,-21.9905],[1503.817,-21.9472],[1507.744,-21.8965],[1511.671,-21.84],[1515.598,-21.7792],[1519.525,-21.7154],[1527.379,-21.585],[1531.306,-21.5212],[1535.233,-21.4604],[1539.16,-21.4039],[1543.087,-21.3533],[1547.014,-21.3099],[1550.857,-21.2614],[1554.699,-21.197],[1558.542,-21.1203],[1562.384,-21.035],[1566.227,-20.9448],[1570.069,-20.8534],[1573.911,-20.7644],[1577.754,-20.6815],[1581.633,-20.5958],[1585.511,-20.4958],[1589.39,-20.3842],[1593.268,-20.264],[1597.147,-20.1381],[1604.904,-19.8805],[1608.782,-19.7545],[1612.661,-19.6343],[1618.115,-19.4612],[1623.57,-19.271],[1629.024,-19.0664],[1634.479,-18.85],[1639.933,-18.6246],[1645.388,-18.3929],[1650.842,-18.1576],[1656.297,-17.9214],[1661.751,-17.6869],[1667.206,-17.457],[1672.661,-17.2343],[1716.923,-15.4541],[1724.195,-15.1758],[1731.468,-14.9204],[1738.741,-14.6842],[1746.014,-14.4636],[1753.286,-14.255],[1760.559,-14.0549],[1767.832,-13.8595],[1775.105,-13.6654],[1782.377,-13.4688],[1789.65,-13.2663],[1796.923,-13.0541],[1800.905,-12.9503],[1804.888,-12.8734],[1808.87,-12.816],[1812.852,-12.7708],[1816.835,-12.7305],[1820.817,-12.6877],[1824.799,-12.6352],[1829.345,-12.5734],[1833.89,-12.5229],[1838.436,-12.4821],[1842.981,-12.4491],[1847.527,-12.422],[1852.072,-12.3992],[1856.618,-12.3788],[1861.163,-12.3591],[1865.709,-12.3381],[1870.254,-12.314],[1874.799,-12.2852],[1878.669,-12.2907],[1882.539,-12.3593],[1886.408,-12.4872],[1890.278,-12.6701],[1894.147,-12.9041],[1898.017,-13.1852],[1901.887,-13.5093],[1905.756,-13.8725],[1909.626,-14.2705],[1913.495,-14.6995],[1917.365,-15.1554],[1921.235,-15.6342],[1925.104,-16.1318],[1928.974,-16.6441],[1932.843,-17.1673],[1936.713,-17.6971],[1940.583,-18.2297],[1944.452,-18.7608],[1948.322,-19.2867],[1952.191,-19.8031],[1956.061,-20.306],[1959.931,-20.7915],[1963.8,-21.2555],[1967.67,-21.6939],[1971.539,-22.1027],[1986.539,-23.6027],[1990.442,-23.9906],[1994.344,-24.3726],[1998.246,-24.7491],[2002.149,-25.1205],[2006.051,-25.4871],[2009.953,-25.8494],[2013.856,-26.2076],[2017.758,-26.5622],[2021.66,-26.9136],[2025.563,-27.262],[2029.465,-27.608],[2033.367,-27.9519],[2037.27,-28.294],[2041.172,-28.6347],[2045.074,-28.9744],[2048.977,-29.3135],[2052.879,-29.6524],[2056.781,-29.9913],[2060.684,-30.3308],[2064.586,-30.6712],[2068.488,-31.0128],[2072.391,-31.356],[2076.293,-31.7012],[2080.195,-32.0488],[2084.098,-32.3992],[2087.722,-32.7213],[2091.346,-33.0319],[2094.971,-33.3329],[2098.595,-33.6261],[2102.219,-33.9132],[2105.844,-34.1961],[2109.468,-34.4766],[2113.092,-34.7565],[2116.717,-35.0375],[2120.341,-35.3216],[2123.966,-35.6106],[2127.868,-35.866],[2131.77,-36.0092],[2135.673,-36.0581],[2139.575,-36.0302],[2143.477,-35.9433],[2147.38,-35.8151],[2151.282,-35.6634],[2155.185,-35.5057],[2159.087,-35.3598],[2162.989,-35.2434],[2166.892,-35.1742],[2173.848,-35.0222],[2180.805,-34.7142],[2187.761,-34.2637],[2194.718,-33.684],[2201.674,-32.9887],[2208.631,-32.191],[2215.587,-31.3044],[2222.544,-30.3423],[2229.5,-29.3181],[2236.457,-28.2453],[2243.413,-27.1373],[2250.37,-26.0074],[2257.326,-24.8691],[2264.283,-23.7358],[2271.24,-22.6209],[2278.196,-21.5379],[2285.153,-20.5001],[2292.109,-19.5209],[2299.066,-18.6138],[2306.022,-17.7921],[2312.979,-17.0694],[2319.935,-16.459],[2326.892,-15.9742],[2330.819,-15.7517],[2334.746,-15.5554],[2338.673,-15.3852],[2342.6,-15.2412],[2346.527,-15.1234],[2350.454,-15.0318],[2354.381,-14.9663],[2358.308,-14.927],[2362.235,-14.914],[2366.162,-14.927],[2370.089,-14.9663],[2374.016,-15.0318],[2378.46,-15.1393],[2382.904,-15.2798],[2387.349,-15.4466],[2391.793,-15.6331],[2396.238,-15.8329],[2405.127,-16.2455],[2409.571,-16.4452],[2414.016,-16.6318],[2417.475,-16.7953],[2420.935,-16.9819],[2424.395,-17.1895],[2427.855,-17.4161],[2431.315,-17.6594],[2434.775,-17.9175],[2438.234,-18.1882],[2441.694,-18.4693],[2445.154,-18.7589],[2448.614,-19.0548],[2452.074,-19.3548],[2458.993,-19.9592],[2462.453,-20.2592],[2465.913,-20.5551],[2469.373,-20.8447],[2472.833,-21.1259],[2476.293,-21.3965],[2516.293,-24.1965],[2520.161,-24.4625],[2524.029,-24.7084],[2527.898,-24.9345],[2531.766,-25.1415],[2535.634,-25.3296],[2539.503,-25.4994],[2543.371,-25.6512],[2547.239,-25.7856],[2551.108,-25.9031],[2554.976,-26.0039],[2558.844,-26.0886],[2562.713,-26.1577],[2566.581,-26.2116],[2570.449,-26.2507],[2574.318,-26.2754],[2578.186,-26.2863],[2582.054,-26.2838],[2585.923,-26.2683],[2589.791,-26.2402],[2593.659,-26.2001],[2597.528,-26.1483],[2601.396,-26.0854],[2605.264,-26.0117],[2609.051,-25.9381],[2612.838,-25.8761],[2616.624,-25.8242],[2620.411,-25.7806],[2624.198,-25.7436],[2627.984,-25.7117],[2631.771,-25.6831],[2639.344,-25.6292],[2643.131,-25.6006],[2646.917,-25.5686],[2650.704,-25.5317],[2654.493,-25.4789],[2658.283,-25.4001],[2662.072,-25.2966],[2665.862,-25.1694],[2669.651,-25.0199],[2673.44,-24.849],[2677.23,-24.6581],[2681.019,-24.4482],[2684.808,-24.2204],[2688.598,-23.9761],[2692.387,-23.7163],[2696.177,-23.4421],[2699.966,-23.1548],[2703.755,-22.8556],[2707.545,-22.5454],[2711.334,-22.2256],[2715.124,-21.8973],[2718.913,-21.5617],[2722.702,-21.2198],[2726.492,-20.873],[2730.281,-20.5222],[2734.07,-20.1688],[2737.86,-19.8138],[2741.649,-19.4584],[2745.439,-19.1038],[2749.228,-18.7511],[2753.017,-18.4015],[2756.807,-18.0562],[2760.596,-17.7163],[2764.386,-17.383],[2768.175,-17.0574],[2771.964,-16.7407],[2775.754,-16.434],[2779.543,-16.1386],[2783.332,-15.8556],[2843.332,-11.6556],[2937.157,-5.0582],[2940.916,-4.7859],[2944.675,-4.5201],[2948.433,-4.263],[2952.192,-4.0169],[2955.951,-3.7838],[2959.71,-3.566],[2963.468,-3.3656],[2967.227,-3.1849],[2970.986,-3.026],[2974.744,-2.8911],[2978.503,-2.7824],[2982.262,-2.702],[2986.021,-2.6522],[2989.779,-2.6351],[2993.538,-2.653],[2997.297,-2.7079],[3001.056,-2.802],[3004.814,-2.9377],[3008.557,-3.0992],[3012.3,-3.2713],[3016.043,-3.4526],[3019.786,-3.6417],[3023.53,-3.8373],[3027.273,-4.038],[3031.016,-4.2423],[3034.759,-4.449],[3038.502,-4.6565],[3042.245,-4.8636],[3045.988,-5.0689],[3049.731,-5.271],[3053.474,-5.4684],[3057.141,-5.6748],[3060.808,-5.9046],[3064.475,-6.1563],[3068.142,-6.4284],[3071.809,-6.7194],[3075.475,-7.0278],[3079.142,-7.3521],[3082.809,-7.6908],[3086.476,-8.0424],[3090.143,-8.4055],[3093.81,-8.7786],[3097.477,-9.1601],[3101.144,-9.5485],[3104.811,-9.9424],[3108.478,-10.3403],[3112.145,-10.7407],[3115.812,-11.1421],[3119.479,-11.543],[3123.146,-11.9418],[3126.813,-12.3373],[3130.48,-12.7277],[3134.146,-13.1117],[3137.813,-13.4877],[3141.48,-13.8542],[3145.147,-14.2099],[3148.951,-14.5474],[3152.755,-14.8758],[3156.558,-15.1961],[3160.362,-15.5093],[3164.166,-15.8164],[3167.97,-16.1184],[3171.773,-16.4163],[3175.577,-16.7112],[3179.381,-17.0041],[3186.988,-17.5879],[3190.792,-17.8808],[3194.596,-18.1757],[3198.399,-18.4736],[3202.203,-18.7757],[3211.203,-19.3697],[3220.203,-19.7432],[3229.203,-19.9435],[3238.203,-20.0178],[3247.203,-20.0134],[3256.203,-19.9774],[3265.203,-19.9572],[3274.203,-20.0]]},
"road/spring": {"copyright":"(C) 2003 by Eric Espi\ufffd","len":22129.813,"segs":[[400.0,0.0],[157.08,0.00333333],[87.266,-0.005],[157.08,0.00333333],[244.346,-0.0025],[100.0,0.0],[305.433,-0.00285714],[7.437,0.005],[7.437,0.00509804],[7.437,0.0052],[7.437,0.00530612],[7.437,0.00541667],[7.437,0.00553191],[7.437,0.00565217],[7.437,0.00577778],[7.437,0.00590909],[7.437,0.00604651],[7.437,0.00619048],[7.437,0.00634146],[7.437,0.0065],[7.437,0.00666667],[7.437,0.00684211],[7.437,0.00702703],[7.437,0.00722222],[7.437,0.00742857],[7.437,0.00764706],[7.437,0.00787879],[7.437,0.008125],[7.437,0.0083871],[7.437,0.00866667],[7.437,0.00896552],[7.437,0.00928571],[7.437,0.00962963],[7.437,0.01],[600.0,0.0],[78.54,-0.0333333],[300.0,0.0],[104.72,-0.005],[5.855,0.005],[5.855,0.00588235],[5.855,0.00714286],[5.855,0.00909091],[5.855,0.0125],[11.71,0.02],[5.855,0.0125],[5.855,0.00909091],[5.855,0.00714286],[5.855,0.00588235],[5.855,0.005],[30.0,0.0],[139.626,0.005],[100.0,0.0],[62.832,0.0333333],[30.0,0.0],[7.819,-0.00125],[7.819,-0.00123932],[7.819,-0.00122881],[7.819,-0.00121849],[7.819,-0.00120833],[7.819,-0.00119835],[7.819,-0.00118852],[7.819,-0.00117886],[7.819,-0.00116935],[7.819,-0.00116],[7.819,-0.00115079],[7.819,-0.00114173],[7.819,-0.00113281],[7.819,-0.00112403],[7.819,-0.00111538],[7.819,-0.00110687],[7.819,-0.00109848],[7.819,-0.00109023],[7.819,-0.00108209],[7.819,-0.00107407],[7.819,-0.00106618],[7.819,-0.00105839],[7.819,-0.00105072],[7.819,-0.00104317],[7.819,-0.00103571],[7.819,-0.00102837],[7.819,-0.00102113],[7.819,-0.00101399],[7.819,-0.00100694],[7.819,-0.001],[41.888,0.0125],[209.44,-0.00125],[52.36,0.01],[100.0,0.0],[27.925,-0.0125],[50.0,0.0],[7.485,-0.0333333],[7.485,-0.03],[7.485,-0.0272727],[7.485,-0.025],[7.485,-0.0230769],[7.485,-0.0214286],[7.485,-0.02],[7.485,-0.01875],[7.485,-0.0176471],[7.485,-0.0166667],[7.818,-0.001],[7.818,-0.00101064],[7.818,-0.00102151],[7.818,-0.00103261],[7.818,-0.00104396],[7.818,-0.00105556],[7.818,-0.00106742],[7.818,-0.00107955],[7.818,-0.00109195],[7.818,-0.00110465],[7.818,-0.00111765],[7.818,-0.00113095],[7.818,-0.00114458],[7.818,-0.00115854],[7.818,-0.00117284],[7.818,-0.0011875],[7.818,-0.00120253],[7.818,-0.00121795],[7.818,-0.00123377],[7.818,-0.00125],[52.36,0.01],[7.72,-0.02],[7.72,-0.0205882],[7.72,-0.0212121],[7.72,-0.021875],[7.72,-0.0225806],[7.72,-0.0233333],[7.72,-0.0241379],[7.72,-0.025],[7.72,-0.0259259],[7.72,-0.0269231],[7.72,-0.028],[7.72,-0.0291667],[7.72,-0.0304348],[7.72,-0.0318182],[7.72,-0.0333333],[7.073,0.002],[7.073,0.00208333],[7.073,0.00217391],[7.073,0.00227273],[7.073,0.00238095],[7.073,0.0025],[7.073,0.00263158],[7.073,0.00277778],[7.073,0.00294118],[7.073,0.003125],[7.073,0.00333333],[7.073,0.00357143],[7.073,0.00384615],[7.073,0.00416667],[7.073,0.00454545],[7.073,0.005],[6.967,0.05],[6.967,0.0466667],[6.967,0.04375],[6.967,0.0411765],[6.967,0.0388889],[6.967,0.0368421],[6.967,0.035],[6.967,0.0333333],[7.521,0.00166667],[7.521,0.00171171],[7.521,0.00175926],[7.521,0.00180952],[7.521,0.00186275],[7.521,0.00191919],[7.521,0.00197917],[7.521,0.00204301],[7.521,0.00211111],[7.521,0.00218391],[7.521,0.0022619],[7.521,0.00234568],[7.521,0.0024359],[7.521,0.00253333],[7.521,0.00263889],[7.521,0.00275362],[7.521,0.00287879],[7.521,0.00301587],[7.521,0.00316667],[7.521,0.00333333],[7.616,-0.00666667],[7.616,-0.00678392],[7.616,-0.00690537],[7.616,-0.00703125],[7.616,-0.0071618],[7.616,-0.0072973],[7.616,-0.00743802],[7.616,-0.00758427],[7.616,-0.00773639],[7.616,-0.00789474],[7.616,-0.0080597],[7.616,-0.00823171],[7.616,-0.00841121],[7.616,-0.00859873],[7.616,-0.00879479],[7.616,-0.009],[7.616,-0.00921502],[7.616,-0.00944056],[7.616,-0.00967742],[7.616,-0.00992647],[7.616,-0.0101887],[7.616,-0.0104651],[7.616,-0.010757],[7.616,-0.0110656],[7.616,-0.0113924],[7.616,-0.0117391],[7.616,-0.0121076],[7.616,-0.0125],[20.0,0.0],[6.017,0.005],[6.017,0.00551724],[6.017,0.00615385],[6.017,0.00695652],[6.017,0.008],[6.017,0.00941176],[6.017,0.0114286],[6.017,0.0145455],[12.94,0.02],[6.923,0.0177778],[6.923,0.016],[6.923,0.0145455],[6.923,0.0133333],[6.923,0.0123077],[6.923,0.0114286],[6.923,0.0106667],[6.923,0.01],[6.191,-0.002],[6.191,-0.00203417],[6.191,-0.00206954],[6.191,-0.00210615],[6.191,-0.00214408],[6.191,-0.00218341],[6.191,-0.0022242],[6.191,-0.00226655],[6.191,-0.00231054],[6.191,-0.00235627],[6.191,-0.00240385],[6.191,-0.00245339],[6.191,-0.00250501],[6.191,-0.00255885],[6.191,-0.00261506],[6.191,-0.0026738],[6.191,-0.00273523],[6.191,-0.00279955],[6.191,-0.00286697],[6.191,-0.00293772],[6.191,-0.00301205],[6.191,-0.00309023],[6.191,-0.00317259],[6.191,-0.00325945],[6.191,-0.00335121],[6.191,-0.00344828],[6.191,-0.00355114],[6.191,-0.00366032],[6.191,-0.00377644],[6.191,-0.00390016],[6.191,-0.00403226],[6.191,-0.00417362],[6.191,-0.00432526],[6.191,-0.00448833],[6.191,-0.00466418],[6.191,-0.00485437],[6.191,-0.00506073],[6.191,-0.00528541],[6.191,-0.00553097],[6.191,-0.00580046],[6.191,-0.00609756],[6.191,-0.00642674],[6.191,-0.00679348],[6.191,-0.00720461],[6.191,-0.00766871],[6.191,-0.00819672],[6.191,-0.00880282],[6.191,-0.0095057],[6.191,-0.0103306],[6.191,-0.0113122],[6.191,-0.0125],[7.798,-0.00125],[7.798,-0.00124138],[7.798,-0.00123288],[7.798,-0.00122449],[7.798,-0.00121622],[7.798,-0.00120805],[7.798,-0.0012],[7.798,-0.00119205],[7.798,-0.00118421],[7.798,-0.00117647],[7.798,-0.00116883],[7.798,-0.00116129],[7.798,-0.00115385],[7.798,-0.0011465],[7.798,-0.00113924],[7.798,-0.00113208],[7.798,-0.001125],[7.798,-0.00111801],[7.798,-0.00111111],[261.799,0.00333333],[6.759,-0.00333333],[6.759,-0.0034749],[6.759,-0.00362903],[6.759,-0.00379747],[6.759,-0.0039823],[6.759,-0.00418605],[6.759,-0.00441176],[6.759,-0.00466321],[6.759,-0.00494505],[6.759,-0.00526316],[6.759,-0.005625],[6.759,-0.00604027],[6.759,-0.00652174],[6.759,-0.00708661],[6.759,-0.00775862],[6.759,-0.00857143],[6.759,-0.00957447],[6.759,-0.0108434],[6.759,-0.0125],[23.562,-0.0333333],[90.0,0.0],[39.27,-0.02],[100.0,0.0],[47.124,0.0166667],[50.0,0.0],[69.813,0.0125],[87.266,-0.001],[50.178,0.04],[139.626,0.0025],[174.533,-0.002],[13.963,0.0125],[34.907,-0.005],[73.304,-0.0166667],[34.907,-0.005],[69.813,0.0125],[62.832,-0.0166667],[50.0,0.0],[47.124,-0.0333333],[52.36,-0.01],[26.18,0.02],[6.217,0.005],[6.217,0.00523256],[6.217,0.0054878],[6.217,0.00576923],[6.217,0.00608108],[6.217,0.00642857],[6.217,0.00681818],[6.217,0.00725806],[6.217,0.00775862],[6.217,0.00833333],[6.217,0.009],[6.217,0.00978261],[6.217,0.0107143],[6.217,0.0118421],[6.217,0.0132353],[6.217,0.015],[6.217,0.0173077],[6.217,0.0204545],[6.217,0.025],[5.583,-0.0333333],[5.583,-0.0241935],[5.583,-0.0189873],[5.583,-0.015625],[5.583,-0.0132743],[5.583,-0.0115385],[5.583,-0.0102041],[5.583,-0.00914634],[5.583,-0.00828729],[5.583,-0.00757576],[5.583,-0.00697674],[5.583,-0.00646552],[5.583,-0.0060241],[5.583,-0.0056391],[5.583,-0.00530035],[5.583,-0.005],[69.813,-0.01],[15.708,0.0333333],[100.0,0.0],[6.981,0.05],[104.72,0.005],[111.701,-0.0125],[7.368,-0.01],[7.368,-0.00941176],[7.368,-0.00888889],[7.368,-0.00842105],[7.368,-0.008],[7.368,-0.00761905],[7.368,-0.00727273],[7.368,-0.00695652],[7.368,-0.00666667],[7.368,-0.0064],[7.368,-0.00615385],[7.368,-0.00592593],[7.368,-0.00571429],[7.368,-0.00551724],[7.368,-0.00533333],[7.368,-0.00516129],[7.368,-0.005],[10.472,0.05],[100.0,0.0],[69.813,-0.01],[6.052,0.01],[6.052,0.0112903],[6.052,0.012963],[6.052,0.0152174],[6.052,0.0184211],[6.052,0.0233333],[6.052,0.0318182],[6.052,0.05],[80.0,0.0],[5.44,-0.02],[5.44,-0.025],[5.44,-0.0333333],[5.44,-0.05],[6.372,-0.02],[6.372,-0.0222222],[6.372,-0.025],[6.372,-0.0285714],[6.372,-0.0333333],[6.372,-0.04],[6.372,-0.05],[5.212,0.005],[5.212,0.00529801],[5.212,0.0056338],[5.212,0.00601504],[5.212,0.00645161],[5.212,0.00695652],[5.212,0.00754717],[5.212,0.00824742],[5.212,0.00909091],[5.212,0.0101266],[5.212,0.0114286],[5.212,0.0131148],[5.212,0.0153846],[5.212,0.0186047],[5.212,0.0235294],[5.212,0.032],[5.212,0.05],[60.0,0.0],[52.36,0.02],[6.791,-0.01],[6.791,-0.00914286],[6.791,-0.00842105],[6.791,-0.00780488],[6.791,-0.00727273],[6.791,-0.00680851],[6.791,-0.0064],[6.791,-0.00603774],[6.791,-0.00571429],[6.791,-0.00542373],[6.791,-0.00516129],[6.791,-0.00492308],[6.791,-0.00470588],[6.791,-0.00450704],[6.791,-0.00432432],[6.791,-0.00415584],[6.791,-0.004],[6.791,-0.00385542],[6.791,-0.00372093],[6.791,-0.00359551],[6.791,-0.00347826],[6.791,-0.00336842],[6.791,-0.00326531],[6.791,-0.00316832],[6.791,-0.00307692],[6.791,-0.00299065],[6.791,-0.00290909],[6.791,-0.00283186],[6.791,-0.00275862],[6.791,-0.00268908],[6.791,-0.00262295],[6.791,-0.00256],[6.791,-0.0025],[36.652,0.0142857],[52.36,-0.0166667],[150.0,0.0],[78.54,0.02],[43.633,0.004],[41.888,0.025],[34.907,0.005],[34.907,-0.01],[104.72,0.00333333],[6.791,-0.005],[6.791,-0.00457143],[6.791,-0.00421053],[6.791,-0.00390244],[6.791,-0.00363636],[6.791,-0.00340426],[6.791,-0.0032],[6.791,-0.00301887],[6.791,-0.00285714],[6.791,-0.00271186],[6.791,-0.00258065],[6.791,-0.00246154],[6.791,-0.00235294],[6.791,-0.00225352],[6.791,-0.00216216],[6.791,-0.00207792],[6.791,-0.002],[6.791,-0.00192771],[6.791,-0.00186047],[6.791,-0.00179775],[6.791,-0.00173913],[6.791,-0.00168421],[6.791,-0.00163265],[6.791,-0.00158416],[6.791,-0.00153846],[6.791,-0.00149533],[6.791,-0.00145455],[6.791,-0.00141593],[6.791,-0.00137931],[6.791,-0.00134454],[6.791,-0.00131148],[6.791,-0.00128],[6.791,-0.00125],[139.626,0.0025],[6.124,-0.01],[6.124,-0.0075],[6.124,-0.006],[6.124,-0.005],[34.907,0.01],[80.0,0.0],[52.36,0.05],[174.533,-0.001],[69.813,-0.0125],[50.0,0.0],[68.068,-0.0333333],[6.769,0.00333333],[6.769,0.00340909],[6.769,0.00348837],[6.769,0.00357143],[6.769,0.00365854],[6.769,0.00375],[6.769,0.00384615],[6.769,0.00394737],[6.769,0.00405405],[6.769,0.00416667],[6.769,0.00428571],[6.769,0.00441176],[6.769,0.00454545],[6.769,0.0046875],[6.769,0.00483871],[6.769,0.005],[6.769,0.00517241],[6.769,0.00535714],[6.769,0.00555556],[6.769,0.00576923],[6.769,0.006],[6.769,0.00625],[6.769,0.00652174],[6.769,0.00681818],[6.769,0.00714286],[6.769,0.0075],[6.769,0.00789474],[6.769,0.00833333],[6.769,0.00882353],[6.769,0.009375],[6.769,0.01],[6.769,0.0107143],[6.769,0.0115385],[6.769,0.0125],[78.54,0.02],[6.605,-0.0333333],[6.605,-0.0275],[6.605,-0.0234043],[6.605,-0.0203704],[6.605,-0.0180328],[6.605,-0.0161765],[6.605,-0.0146667],[6.605,-0.0134146],[6.605,-0.0123596],[6.605,-0.0114583],[6.605,-0.0106796],[6.605,-0.01],[26.18,-0.02],[6.052,0.05],[6.052,0.0318182],[6.052,0.0233333],[6.052,0.0184211],[6.052,0.0152174],[6.052,0.012963],[6.052,0.0112903],[6.052,0.01],[261.799,-0.000666667],[69.813,0.01],[27.925,-0.025],[314.159,-0.00333333],[27.925,-0.05],[7.671,0.000833333],[7.671,0.00084058],[7.671,0.000847953],[7.671,0.000855457],[7.671,0.000863095],[7.671,0.000870871],[7.671,0.000878788],[7.671,0.00088685],[7.671,0.000895062],[7.671,0.000903427],[7.671,0.00091195],[7.671,0.000920635],[7.671,0.000929487],[7.671,0.000938511],[7.671,0.000947712],[7.671,0.000957096],[7.671,0.000966667],[7.671,0.000976431],[7.671,0.000986395],[7.671,0.000996564],[7.671,0.00100694],[7.671,0.00101754],[7.671,0.00102837],[7.671,0.00103943],[7.671,0.00105072],[7.671,0.00106227],[7.671,0.00107407],[7.671,0.00108614],[7.671,0.00109848],[7.671,0.00111111],[7.671,0.00112403],[7.671,0.00113725],[7.671,0.00115079],[7.671,0.00116466],[7.671,0.00117886],[7.671,0.00119342],[7.671,0.00120833],[7.671,0.00122363],[7.671,0.00123932],[7.671,0.00125541],[7.671,0.00127193],[7.671,0.00128889],[7.671,0.00130631],[7.671,0.0013242],[7.671,0.00134259],[7.671,0.0013615],[7.671,0.00138095],[7.671,0.00140097],[7.671,0.00142157],[7.671,0.00144279],[7.671,0.00146465],[7.671,0.00148718],[7.671,0.00151042],[7.671,0.00153439],[7.671,0.00155914],[7.671,0.0015847],[7.671,0.00161111],[7.671,0.00163842],[7.671,0.00166667],[27.925,0.0125],[7.429,-0.0025],[7.429,-0.00241935],[7.429,-0.00234375],[7.429,-0.00227273],[7.429,-0.00220588],[7.429,-0.00214286],[7.429,-0.00208333],[7.429,-0.00202703],[7.429,-0.00197368],[7.429,-0.00192308],[7.429,-0.001875],[7.429,-0.00182927],[7.429,-0.00178571],[7.429,-0.00174419],[7.429,-0.00170455],[7.429,-0.00166667],[7.429,-0.00163043],[7.429,-0.00159574],[7.429,-0.0015625],[7.429,-0.00153061],[7.429,-0.0015],[7.429,-0.00147059],[7.429,-0.00144231],[7.429,-0.00141509],[7.429,-0.00138889],[7.429,-0.00136364],[7.429,-0.00133929],[7.429,-0.00131579],[7.429,-0.0012931],[7.429,-0.00127119],[7.429,-0.00125],[7.429,-0.00122951],[7.429,-0.00120968],[7.429,-0.00119048],[7.429,-0.00117187],[7.429,-0.00115385],[7.429,-0.00113636],[7.429,-0.0011194],[7.429,-0.00110294],[7.429,-0.00108696],[7.429,-0.00107143],[7.429,-0.00105634],[7.429,-0.00104167],[7.429,-0.0010274],[7.429,-0.00101351],[7.429,-0.001],[69.813,-0.0025],[87.266,0.002],[41.888,-0.0125],[139.626,0.0025],[366.519,0.00142857],[34.907,-0.005],[209.44,-0.00166667],[34.907,-0.01],[157.08,0.00333333],[200.0,0.0],[69.813,0.005],[69.813,-0.005],[300.0,0.0],[69.813,-0.005],[69.813,0.005],[87.266,0.002],[27.925,-0.0125],[52.36,-0.0333333],[100.0,0.0],[104.72,0.01],[55.851,-0.0125],[80.0,0.0],[34.907,-0.025],[26.18,0.0333333],[120.0,0.0],[41.888,0.0166667],[52.36,-0.01],[104.72,-0.00333333],[26.18,-0.0333333],[69.813,-0.005],[34.907,-0.02],[741.765,0.00117647],[34.907,-0.01],[52.36,0.00666667],[139.626,-0.005],[41.888,-0.0125],[43.633,0.02],[50.0,0.0],[34.907,0.025],[139.626,-0.01],[50.0,0.0],[48.869,0.025],[104.72,-0.00833333],[17.453,-0.02],[5.312,0.02],[5.312,0.0285714],[10.624,0.05],[5.312,0.0285714],[5.312,0.02],[87.266,-0.01],[7.72,0.01],[7.72,0.00987013],[7.72,0.00974359],[7.72,0.00962025],[7.72,0.0095],[7.72,0.00938272],[7.72,0.00926829],[7.72,0.00915663],[7.72,0.00904762],[7.72,0.00894118],[7.72,0.00883721],[7.72,0.00873563],[7.72,0.00863636],[7.72,0.00853933],[7.72,0.00844444],[7.72,0.00835165],[7.72,0.00826087],[7.72,0.00817204],[7.72,0.00808511],[7.72,0.008],[7.72,0.00791667],[7.72,0.00783505],[7.72,0.0077551],[7.72,0.00767677],[7.72,0.0076],[7.72,0.00752475],[7.72,0.00745098],[7.72,0.00737864],[7.72,0.00730769],[7.72,0.0072381],[7.72,0.00716981],[7.72,0.0071028],[7.72,0.00703704],[7.72,0.00697248],[7.72,0.00690909],[7.72,0.00684685],[7.72,0.00678571],[7.72,0.00672566],[7.72,0.00666667],[52.36,-0.02],[6.403,0.00666667],[6.403,0.00684327],[6.403,0.00702948],[6.403,0.00722611],[6.403,0.00743405],[6.403,0.00765432],[6.403,0.00788804],[6.403,0.00813648],[6.403,0.00840108],[6.403,0.00868347],[6.403,0.00898551],[6.403,0.00930931],[6.403,0.00965732],[6.403,0.0100324],[6.403,0.0104377],[6.403,0.0108772],[6.403,0.0113553],[6.403,0.0118774],[6.403,0.0124498],[6.403,0.0130802],[6.403,0.0137778],[6.403,0.014554],[6.403,0.0154229],[6.403,0.0164021],[6.403,0.0175141],[6.403,0.0187879],[6.403,0.0202614],[6.403,0.0219858],[6.403,0.024031],[6.403,0.0264957],[6.403,0.0295238],[6.403,0.0333333],[41.888,-0.0333333],[87.266,0.01],[34.907,0.02],[26.18,-0.0333333],[50.0,0.0],[69.813,-0.0125],[104.72,0.01],[41.888,0.00833333],[78.54,-0.0333333],[83.776,0.025],[97.738,0.0125],[6.639,-0.01],[6.639,-0.0105263],[6.639,-0.0111111],[6.639,-0.0117647],[6.639,-0.0125],[6.639,-0.0133333],[6.639,-0.0142857],[6.639,-0.0153846],[6.639,-0.0166667],[6.639,-0.0181818],[6.639,-0.02],[6.639,-0.0222222],[6.639,-0.025],[6.639,-0.0285714],[6.639,-0.0333333],[6.017,0.0333333],[6.017,0.0242424],[6.017,0.0190476],[6.017,0.0156863],[6.017,0.0133333],[6.017,0.0115942],[6.017,0.0102564],[6.017,0.0091954],[6.017,0.00833333],[27.925,0.0125],[148.353,-0.00588235],[20.944,0.0166667],[89.012,-0.00588235],[41.888,0.00833333],[52.36,0.01],[17.453,0.02],[55.851,-0.0125],[69.813,-0.01],[17.453,-0.02],[104.72,0.00833333],[36.652,-0.0142857],[50.0,0.0],[83.776,0.0125],[45.379,0.00769231],[87.266,-0.01],[100.0,0.0],[7.533,-0.005],[7.533,-0.00508772],[7.533,-0.00517857],[7.533,-0.00527273],[7.533,-0.00537037],[7.533,-0.0054717],[7.533,-0.00557692],[7.533,-0.00568627],[7.533,-0.0058],[7.533,-0.00591837],[7.533,-0.00604167],[7.533,-0.00617021],[7.533,-0.00630435],[7.533,-0.00644444],[7.533,-0.00659091],[7.533,-0.00674419],[7.533,-0.00690476],[7.533,-0.00707317],[7.533,-0.00725],[7.533,-0.0074359],[7.533,-0.00763158],[7.533,-0.00783784],[7.533,-0.00805556],[7.533,-0.00828571],[7.533,-0.00852941],[7.533,-0.00878788],[7.533,-0.0090625],[7.533,-0.00935484],[7.533,-0.00966667],[7.533,-0.01],[20.0,0.0],[87.266,-0.01],[87.266,0.01],[50.0,0.0],[87.266,0.01],[87.266,-0.01],[20.0,0.0],[157.08,-0.01],[180.0,0.0],[87.266,-0.01],[261.799,0.00333333],[100.0,0.0],[157.08,0.01],[165.732,0.0],[157.08,-0.01],[200.823,0.0],[122.173,-0.02],[150.0,0.0],[122.173,0.02],[400.0,0.0]],"turn":-6.28319,"width":12.0,"z":[[0.0,0.0],[400.0,0.0],[407.854,0.0077],[415.708,0.0298],[423.562,0.0654],[431.416,0.1131],[439.27,0.1718],[447.124,0.2403],[454.978,0.3175],[462.832,0.4021],[470.686,0.493],[478.54,0.589],[486.394,0.689],[494.248,0.7917],[502.102,0.8959],[509.956,1.0006],[517.81,1.1045],[525.664,1.2064],[533.518,1.3051],[541.372,1.3996],[549.226,1.4885],[557.08,1.5708],[565.013,1.6088],[572.946,1.5721],[580.88,1.4724],[588.813,1.3217],[596.746,1.1315],[604.68,0.9138],[612.613,0.6804],[620.546,0.4431],[628.479,0.2136],[636.413,0.0038],[644.346,-0.1745],[652.2,-0.3393],[660.054,-0.5185],[667.908,-0.7112],[675.762,-0.9159],[683.616,-1.1317],[691.47,-1.3573],[699.324,-1.5916],[707.178,-1.8333],[715.032,-2.0813],[722.886,-2.3344],[730.74,-2.5914],[738.594,-2.8512],[746.448,-3.1125],[754.302,-3.3742],[762.156,-3.6352],[770.01,-3.8942],[777.864,-4.15],[785.718,-4.4015],[793.572,-4.6476],[801.426,-4.8869],[809.308,-5.1184],[817.19,-5.3402],[825.072,-5.5528],[832.954,-5.7567],[840.836,-5.9524],[848.719,-6.1404],[856.601,-6.3211],[864.483,-6.4952],[872.365,-6.663],[880.247,-6.8251],[888.129,-6.9819],[896.011,-7.1339],[903.893,-7.2817],[911.776,-7.4258],[919.658,-7.5665],[927.54,-7.7045],[935.422,-7.8401],[943.304,-7.974],[951.186,-8.1065],[959.068,-8.2383],[966.951,-8.3697],[974.833,-8.5012],[982.715,-8.6334],[990.597,-8.7668],[998.479,-8.9018],[1006.361,-9.0389],[1014.243,-9.1787],[1022.125,-9.3216],[1030.008,-9.4681],[1037.89,-9.6187],[1045.772,-9.7738],[1053.464,-9.9163],[1061.156,-10.0378],[1068.849,-10.1412],[1076.541,-10.229],[1084.233,-10.3041],[1091.926,-10.3692],[1099.618,-10.427],[1107.31,-10.4803],[1115.003,-10.5317],[1122.695,-10.584],[1130.387,-10.64],[1138.08,-10.7024],[1145.772,-10.7738],[1153.603,-10.86],[1161.435,-10.9614],[1169.267,-11.0769],[1177.098,-11.2057],[1184.93,-11.3469],[1192.761,-11.4995],[1200.593,-11.6627],[1208.425,-11.8354],[1216.256,-12.0167],[1224.088,-12.2058],[1231.919,-12.4016],[1239.751,-12.6034],[1247.583,-12.8101],[1255.414,-13.0208],[1263.246,-13.2345],[1271.078,-13.4505],[1278.909,-13.6677],[1286.741,-13.8852],[1294.572,-14.102],[1302.404,-14.3174],[1310.236,-14.5302],[1318.067,-14.7397],[1325.899,-14.9448],[1333.73,-15.1447],[1341.562,-15.3384],[1349.394,-15.525],[1357.225,-15.7036],[1365.057,-15.8732],[1372.888,-16.0329],[1380.72,-16.1818],[1388.552,-16.319],[1396.383,-16.4435],[1404.215,-16.5544],[1412.046,-16.6508],[1419.878,-16.7317],[1427.71,-16.7963],[1435.541,-16.8436],[1443.373,-16.8726],[1451.204,-16.8825],[1458.642,-16.8657],[1466.079,-16.8169],[1473.516,-16.7388],[1480.953,-16.6339],[1488.39,-16.5048],[1495.827,-16.3539],[1503.264,-16.1838],[1510.701,-15.9972],[1518.139,-15.7965],[1525.576,-15.5843],[1533.013,-15.3632],[1540.45,-15.1357],[1547.887,-14.9044],[1555.324,-14.6718],[1562.761,-14.4405],[1570.198,-14.213],[1577.636,-13.9919],[1585.073,-13.7797],[1592.51,-13.579],[1599.947,-13.3924],[1607.384,-13.2223],[1614.821,-13.0714],[1622.258,-12.9423],[1629.695,-12.8374],[1637.133,-12.7593],[1644.57,-12.7105],[1652.007,-12.6937],[1659.699,-12.7442],[1667.391,-12.8849],[1675.084,-13.0993],[1682.776,-13.371],[1690.468,-13.6837],[1698.161,-14.021],[1705.853,-14.3664],[1713.545,-14.7037],[1721.238,-15.0164],[1728.93,-15.2882],[1736.622,-15.5025],[1744.315,-15.6432],[1752.007,-15.6937],[1759.699,-15.6095],[1767.391,-15.3751],[1775.084,-15.0178],[1782.776,-14.5649],[1790.468,-14.0437],[1798.161,-13.4816],[1805.853,-12.9058],[1813.545,-12.3437],[1821.238,-11.8225],[1828.93,-11.3696],[1836.622,-11.0123],[1844.315,-10.7779],[1852.007,-10.6937],[1859.699,-10.7274],[1867.391,-10.8212],[1875.084,-10.9641],[1882.776,-11.1452],[1890.468,-11.3537],[1898.161,-11.5785],[1905.853,-11.8089],[1913.545,-12.0337],[1921.238,-12.2422],[1928.93,-12.4233],[1936.622,-12.5663],[1944.315,-12.66],[1952.007,-12.6937],[1959.699,-12.7442],[1967.391,-12.8849],[1975.084,-13.0993],[1982.776,-13.371],[1990.468,-13.6837],[1998.161,-14.021],[2005.853,-14.3664],[2013.545,-14.7037],[2021.238,-15.0164],[2028.93,-15.2882],[2036.622,-15.5025],[2044.315,-15.6432],[2052.007,-15.6937],[2059.699,-15.6095],[2067.391,-15.3751],[2075.084,-15.0178],[2082.776,-14.5649],[2090.468,-14.0437],[2098.161,-13.4816],[2105.853,-12.9058],[2113.545,-12.3437],[2121.238,-11.8225],[2128.93,-11.3696],[2136.622,-11.0123],[2144.315,-10.7779],[2152.007,-10.6937],[2159.507,-10.7113],[2167.007,-10.7593],[2174.507,-10.8308],[2182.007,-10.9187],[2189.507,-11.016],[2197.007,-11.1156],[2204.507,-11.2105],[2212.007,-11.2937],[2218.674,-11.3696],[2232.007,-11.5437],[2238.674,-11.6196],[2245.34,-11.6733],[2252.007,-11.6937],[2330.547,-11.6937],[2337.69,-11.9153],[2344.832,-12.4867],[2351.975,-13.2681],[2359.118,-14.1194],[2366.261,-14.9007],[2373.404,-15.4721],[2380.547,-15.6937],[2388.441,-15.6336],[2396.336,-15.4619],[2404.231,-15.1918],[2412.126,-14.8364],[2420.02,-14.4089],[2427.915,-13.9223],[2435.81,-13.3898],[2443.705,-12.8245],[2451.599,-12.2395],[2459.494,-11.6479],[2467.389,-11.0629],[2475.284,-10.4976],[2483.178,-9.9651],[2491.073,-9.4785],[2498.968,-9.051],[2506.862,-8.6956],[2514.757,-8.4255],[2522.652,-8.2538],[2530.547,-8.1937],[2538.239,-8.16],[2545.931,-8.0663],[2553.624,-7.9233],[2561.316,-7.7422],[2569.008,-7.5337],[2576.701,-7.3089],[2584.393,-7.0785],[2592.085,-6.8537],[2599.777,-6.6452],[2607.47,-6.4641],[2615.162,-6.3212],[2622.854,-6.2274],[2630.547,-6.1937],[3167.987,-6.1937],[3175.807,-6.1654],[3183.626,-6.0827],[3191.445,-5.9487],[3199.265,-5.7664],[3207.084,-5.5392],[3214.903,-5.2701],[3222.723,-4.9622],[3230.542,-4.6187],[3238.361,-4.2428],[3246.18,-3.8375],[3254.0,-3.4061],[3261.819,-2.9516],[3269.638,-2.4772],[3277.458,-1.9861],[3285.277,-1.4813],[3293.096,-0.9661],[3300.916,-0.4435],[3308.735,0.0832],[3316.554,0.611],[3324.374,1.1367],[3332.193,1.6571],[3340.012,2.1692],[3347.831,2.6698],[3355.651,3.1557],[3363.47,3.6238],[3371.289,4.0709],[3379.109,4.494],[3386.928,4.8898],[3394.747,5.2553],[3402.567,5.5873],[3409.548,5.8879],[3416.529,6.2233],[3423.511,6.5821],[3437.473,7.3229],[3444.455,7.6817],[3884.179,29.6679],[3891.664,30.0755],[3899.149,30.5098],[3906.634,30.9662],[3914.119,31.4398],[3921.604,31.9259],[3929.09,32.4199],[3936.575,32.9171],[3944.06,33.4127],[3951.545,33.902],[3959.03,34.3803],[3966.848,34.8668],[3974.666,35.3825],[3982.484,35.9248],[3990.302,36.4914],[3998.12,37.0801],[4005.939,37.6884],[4013.757,38.314],[4021.575,38.9544],[4029.393,39.6075],[4037.211,40.2708],[4045.029,40.9419],[4052.847,41.6185],[4060.665,42.2983],[4068.484,42.9788],[4076.302,43.6578],[4084.12,44.3328],[4091.938,45.0016],[4099.756,45.6617],[4107.574,46.3109],[4115.392,46.9467],[4167.752,51.1354],[4175.472,51.7378],[4183.192,52.2832],[4190.912,52.778],[4198.633,53.2285],[4206.353,53.641],[4214.073,54.0218],[4221.793,54.3773],[4229.513,54.7139],[4237.233,55.0377],[4252.673,55.6728],[4260.393,55.9967],[4268.113,56.3332],[4275.834,56.6887],[4283.554,57.0696],[4290.627,57.4791],[4297.7,57.9405],[4304.774,58.4485],[4311.847,58.9976],[4318.92,59.5825],[4325.994,60.1979],[4333.067,60.8383],[4340.14,61.4983],[4347.214,62.1727],[4354.287,62.8561],[4361.36,63.543],[4368.434,64.2281],[4375.507,64.9061],[4382.58,65.5716],[4389.654,66.2191],[4396.727,66.8434],[4403.694,67.3608],[4410.662,67.7917],[4417.629,68.1562],[4424.596,68.4742],[4431.563,68.7656],[4438.53,69.0503],[4445.498,69.3483],[4452.465,69.6796],[4459.986,70.0644],[4467.508,70.4335],[4475.029,70.787],[4482.55,71.1247],[4490.071,71.4467],[4497.593,71.753],[4505.114,72.0436],[4512.635,72.3185],[4520.157,72.5777],[4527.678,72.8212],[4535.199,73.0489],[4542.721,73.261],[4550.242,73.4573],[4557.763,73.638],[4565.284,73.8029],[4572.806,73.9521],[4580.327,74.0857],[4587.848,74.2035],[4595.37,74.3056],[4602.891,74.392],[4610.507,74.4597],[4618.124,74.5062],[4625.74,74.5326],[4633.356,74.54],[4640.973,74.5297],[4648.589,74.503],[4656.206,74.461],[4663.822,74.4048],[4671.438,74.3358],[4679.055,74.2552],[4686.671,74.1641],[4694.287,74.0637],[4701.904,73.9553],[4709.52,73.84],[4717.136,73.7191],[4724.753,73.5938],[4732.369,73.4653],[4739.985,73.3347],[4747.602,73.2034],[4755.218,73.0724],[4762.835,72.9431],[4770.451,72.8165],[4778.067,72.694],[4785.684,72.5768],[4793.3,72.4659],[4800.916,72.3627],[4808.533,72.2684],[4816.149,72.1841],[4822.816,72.0434],[4836.149,71.5841],[4842.167,71.3507],[4848.184,71.0903],[4854.201,70.8084],[4860.219,70.5103],[4866.236,70.2015],[4878.271,69.573],[4884.289,69.2642],[4890.306,68.9661],[4952.61,66.3481],[4958.801,66.0336],[4964.992,65.7252],[4971.184,65.4226],[4977.375,65.1257],[4983.566,64.8342],[4989.758,64.5481],[4995.949,64.2672],[5002.14,63.9911],[5008.331,63.7198],[5014.523,63.4531],[5020.714,63.1908],[5026.905,62.9328],[5033.097,62.6787],[5039.288,62.4285],[5045.479,62.1819],[5051.67,61.9389],[5057.862,61.6991],[5064.053,61.4624],[5070.244,61.2287],[5076.436,60.9977],[5082.627,60.7693],[5088.818,60.5433],[5095.009,60.3194],[5101.201,60.0976],[5107.392,59.8776],[5113.583,59.6593],[5119.774,59.4424],[5125.966,59.2268],[5132.157,59.0123],[5138.348,58.7987],[5144.54,58.5858],[5150.731,58.3735],[5156.922,58.1616],[5169.305,57.7381],[5175.496,57.5262],[5181.687,57.3139],[5187.879,57.101],[5194.07,56.8874],[5200.261,56.6729],[5206.452,56.4573],[5212.644,56.2405],[5218.835,56.0221],[5225.026,55.8021],[5231.218,55.5803],[5237.409,55.3565],[5243.6,55.1304],[5249.791,54.902],[5255.983,54.671],[5262.174,54.4373],[5268.365,54.2006],[5276.163,53.9744],[5283.961,53.7633],[5291.759,53.566],[5299.557,53.3813],[5307.355,53.2079],[5315.153,53.0444],[5322.951,52.8895],[5330.75,52.742],[5338.548,52.6005],[5346.346,52.4638],[5354.144,52.3306],[5361.942,52.1995],[5369.74,52.0693],[5377.538,51.9387],[5385.336,51.8063],[5393.134,51.6709],[5400.932,51.5312],[5408.73,51.3858],[5416.528,51.2336],[5424.461,51.0702],[5432.395,50.8976],[5440.328,50.7163],[5448.261,50.5266],[5456.194,50.3291],[5464.128,50.1242],[5472.061,49.9123],[5479.994,49.6938],[5487.928,49.4692],[5495.861,49.239],[5503.794,49.0034],[5511.728,48.7631],[5519.661,48.5184],[5527.594,48.2698],[5535.528,48.0176],[5543.461,47.7624],[5551.394,47.5046],[5559.328,47.2446],[5567.261,46.9829],[5575.194,46.7198],[5583.128,46.4559],[5598.994,45.9271],[5606.927,45.6632],[5614.861,45.4001],[5622.794,45.1384],[5630.727,44.8784],[5638.661,44.6206],[5646.594,44.3654],[5654.527,44.1133],[5662.461,43.8646],[5670.394,43.6199],[5678.327,43.3796],[5685.086,43.1279],[5691.844,42.8457],[5698.603,42.5357],[5705.362,42.2004],[5712.12,41.8425],[5718.879,41.4646],[5725.637,41.0693],[5732.396,40.6592],[5739.154,40.2369],[5745.913,39.8051],[5752.672,39.3662],[5759.43,38.9231],[5766.189,38.4781],[5772.947,38.0341],[5779.706,37.5935],[5786.464,37.1591],[5793.223,36.7333],[5799.982,36.3188],[5806.74,35.9183],[5830.302,34.7402],[5837.802,34.4012],[5845.302,34.1277],[5852.802,33.9105],[5860.302,33.7402],[5867.802,33.6074],[5875.302,33.5027],[5882.802,33.4168],[5897.802,33.2637],[5905.302,33.1777],[5912.802,33.073],[5920.302,32.9402],[5928.156,32.7549],[5936.01,32.5255],[5943.864,32.2711],[5951.718,32.0103],[5959.572,31.7621],[5967.264,31.5427],[5974.957,31.3443],[5982.649,31.164],[5990.341,30.9993],[5998.033,30.8472],[6005.726,30.7052],[6013.418,30.5705],[6021.11,30.4403],[6028.803,30.312],[6036.495,30.1827],[6044.187,30.0498],[6051.88,29.9105],[6059.572,29.7621],[6067.426,29.629],[6075.28,29.5352],[6083.134,29.4676],[6098.842,29.3585],[6106.696,29.2909],[6113.839,29.2384],[6120.982,29.218],[6128.124,29.2209],[6135.267,29.2384],[6142.41,29.2617],[6149.553,29.2821],[6156.696,29.2909],[6164.453,29.3234],[6172.21,29.4135],[6179.967,29.5494],[6187.724,29.7199],[6195.481,29.9134],[6210.995,30.3232],[6218.752,30.5167],[6226.509,30.6871],[6234.442,30.8733],[6242.376,31.1094],[6250.309,31.3874],[6258.242,31.6995],[6266.176,32.0378],[6274.109,32.3944],[6282.042,32.7616],[6289.976,33.1314],[6297.909,33.4959],[6305.842,33.8474],[6313.775,34.1778],[6320.944,34.4836],[6328.112,34.8215],[6335.28,35.1828],[6342.449,35.5588],[6349.617,35.9406],[6356.785,36.3195],[6363.954,36.6867],[6371.711,37.0829],[6379.468,37.495],[6387.225,37.9214],[6394.982,38.3607],[6402.739,38.8115],[6410.496,39.2724],[6418.253,39.7419],[6426.01,40.2185],[6433.767,40.701],[6441.524,41.1877],[6449.281,41.6773],[6464.795,42.6594],[6472.552,43.149],[6480.309,43.6357],[6488.066,44.1181],[6495.823,44.5948],[6503.58,45.0643],[6511.513,45.5473],[6519.447,46.0438],[6527.38,46.5528],[6535.313,47.0732],[6543.247,47.6041],[6551.18,48.1445],[6559.113,48.6935],[6567.047,49.2499],[6574.98,49.813],[6582.913,50.3816],[6590.846,50.9548],[6598.78,51.5316],[6606.713,52.111],[6614.646,52.6921],[6622.58,53.2738],[6630.513,53.8552],[6638.446,54.4353],[6646.38,55.0131],[6654.313,55.5876],[6662.246,56.1578],[6670.18,56.7228],[6678.113,57.2816],[6685.094,57.7179],[6692.076,58.1194],[6699.057,58.5131],[6706.038,58.8678],[6713.02,59.2001],[6720.001,59.5268],[6726.982,59.8647],[6734.313,60.2173],[6741.643,60.5449],[6748.973,60.8521],[6756.304,61.1431],[6763.634,61.4224],[6770.964,61.6943],[6778.295,61.9634],[6785.625,62.2339],[6792.956,62.5102],[6800.286,62.7968],[6807.267,63.1012],[6814.249,63.4447],[6821.23,63.8105],[6828.211,64.1819],[6835.193,64.5422],[6842.95,64.9463],[6850.707,65.3792],[6858.464,65.835],[6866.221,66.3081],[6873.978,66.7927],[6889.492,67.7733],[6897.249,68.2579],[6905.006,68.731],[6912.86,69.239],[6920.714,69.8109],[6928.568,70.4318],[6936.422,71.0872],[6944.276,71.7621],[6952.13,72.442],[6959.984,73.112],[6967.838,73.7575],[6974.98,74.31],[6982.123,74.8304],[6989.266,75.3275],[6996.409,75.81],[7003.552,76.2867],[7010.695,76.7663],[7017.838,77.2575],[7025.692,77.7833],[7033.546,78.2698],[7041.4,78.7301],[7057.107,79.6246],[7064.961,80.0849],[7072.441,80.4147],[7079.921,80.5429],[7087.401,80.5246],[7094.881,80.4147],[7102.361,80.2681],[7109.841,80.1399],[7117.321,80.0849],[7123.866,80.0563],[7130.411,79.9868],[7136.956,79.9009],[7143.501,79.8231],[7149.719,79.7381],[7155.936,79.638],[7162.153,79.5243],[7168.371,79.3982],[7174.588,79.261],[7180.805,79.1139],[7187.023,78.9583],[7193.24,78.7955],[7199.457,78.6266],[7205.675,78.453],[7211.892,78.2761],[7218.109,78.0969],[7224.327,77.917],[7230.544,77.7374],[7236.761,77.5596],[7242.979,77.3847],[7249.196,77.2142],[7255.413,77.0492],[7261.631,76.891],[7267.214,76.7313],[7272.796,76.5546],[7278.379,76.3626],[7283.962,76.1571],[7289.545,75.9399],[7295.128,75.7126],[7300.711,75.4771],[7306.294,75.2351],[7311.877,74.9884],[7317.46,74.7388],[7323.043,74.488],[7328.626,74.2378],[7334.209,73.99],[7339.792,73.7462],[7345.375,73.5084],[7350.957,73.2782],[7358.715,73.0617],[7366.472,72.874],[7374.229,72.7093],[7381.986,72.5618],[7389.743,72.4258],[7405.257,72.1654],[7413.014,72.0294],[7420.771,71.8819],[7428.625,71.7641],[7436.479,71.7248],[7536.479,71.7248],[7543.46,71.655],[7550.94,71.5699],[7558.42,71.4657],[7565.9,71.3447],[7573.38,71.2093],[7580.86,71.0616],[7588.34,70.9039],[7595.82,70.7387],[7603.3,70.5681],[7610.78,70.3945],[7618.26,70.2201],[7625.74,70.0472],[7633.22,69.8781],[7640.7,69.7152],[7648.18,69.5606],[7656.158,69.39],[7664.137,69.1991],[7672.116,68.9903],[7680.094,68.766],[7688.073,68.5287],[7696.052,68.2808],[7704.03,68.0247],[7712.009,67.763],[7719.988,67.498],[7727.966,67.2321],[7735.945,66.9679],[7743.923,66.7078],[7751.902,66.4542],[7759.881,66.2096],[7767.249,65.9698],[7774.616,65.7135],[7781.984,65.4422],[7789.352,65.1577],[7796.72,64.8614],[7804.088,64.555],[7811.456,64.2401],[7818.823,63.9182],[7826.191,63.591],[7833.559,63.2601],[7840.927,62.9271],[7848.295,62.5935],[7855.663,62.261],[7863.03,61.9312],[7870.398,61.6056],[7877.766,61.2858],[7885.134,60.9736],[7890.37,60.8034],[7895.606,60.6594],[7903.298,60.4173],[7910.99,60.1542],[7918.683,59.8729],[7926.375,59.5761],[7934.067,59.2666],[7941.76,58.9471],[7949.452,58.6203],[7957.144,58.2889],[7964.837,57.9557],[7972.529,57.6235],[7980.221,57.2948],[7987.914,56.9726],[7995.606,56.6594],[8003.363,56.3329],[8011.12,55.9776],[8018.877,55.5993],[8026.634,55.2038],[8034.391,54.7968],[8049.905,53.9713],[8057.662,53.5643],[8065.419,53.1688],[8071.471,52.7577],[8077.522,52.3146],[8083.574,51.8471],[8089.626,51.3623],[8095.677,50.8678],[8101.729,50.3708],[8107.781,49.8787],[8113.832,49.3989],[8121.105,48.9877],[8128.378,48.6223],[8135.65,48.2953],[8142.923,47.9996],[8150.196,47.7279],[8157.469,47.4731],[8164.741,47.2279],[8172.014,46.985],[8179.287,46.7374],[8186.559,46.4777],[8193.832,46.1989],[8199.272,46.008],[8204.712,45.8934],[8210.152,45.8094],[8215.592,45.7102],[8221.964,45.6076],[8228.336,45.5677],[8234.708,45.5734],[8241.08,45.6076],[8247.452,45.6532],[8253.824,45.6931],[8260.196,45.7102],[8348.791,45.7102],[8356.291,45.6926],[8363.791,45.6445],[8371.291,45.5731],[8378.791,45.4852],[8386.291,45.3879],[8393.791,45.2883],[8401.291,45.1934],[8408.791,45.1102],[8416.271,45.0155],[8423.751,44.8873],[8431.231,44.7346],[8438.711,44.5667],[8446.191,44.3927],[8453.671,44.2217],[8461.151,44.063],[8467.943,43.8972],[8474.734,43.7179],[8481.526,43.526],[8488.317,43.3222],[8495.108,43.1075],[8501.9,42.8828],[8508.691,42.6489],[8515.483,42.4067],[8522.274,42.157],[8529.065,41.9008],[8535.857,41.6389],[8542.648,41.3722],[8549.44,41.1016],[8556.231,40.8279],[8563.022,40.552],[8569.814,40.2748],[8576.605,39.9972],[8583.397,39.72],[8590.188,39.4441],[8596.979,39.1704],[8603.771,38.8998],[8610.562,38.6331],[8617.354,38.3712],[8624.145,38.1149],[8630.936,37.8653],[8637.728,37.6231],[8644.519,37.3891],[8651.311,37.1644],[8658.102,36.9497],[8664.893,36.746],[8671.685,36.554],[8678.476,36.3747],[8685.268,36.209],[8721.92,35.4759],[8729.4,35.2867],[8736.88,35.0302],[8744.36,34.7249],[8751.839,34.3891],[8759.319,34.041],[8766.799,33.6991],[8774.279,33.3815],[8782.174,33.0577],[8790.069,32.7185],[8797.964,32.3653],[8805.858,31.9994],[8813.753,31.6222],[8821.648,31.2349],[8829.543,30.8388],[8837.437,30.4353],[8845.332,30.0257],[8853.227,29.6113],[8861.122,29.1934],[8869.016,28.7733],[8876.911,28.3523],[8884.806,27.9318],[8892.7,27.513],[8900.595,27.0973],[8908.49,26.6859],[8916.385,26.2802],[8924.279,25.8815],[8932.133,25.5187],[8939.987,25.2092],[8947.841,24.9438],[8955.695,24.7129],[8963.549,24.5071],[8971.403,24.317],[8979.257,24.1333],[8987.111,23.9463],[8994.965,23.7468],[9002.819,23.5254],[9010.091,23.3415],[9017.364,23.2183],[9024.636,23.1436],[9031.908,23.1052],[9039.18,23.091],[9046.452,23.089],[9053.434,23.1104],[9060.415,23.1666],[9067.396,23.2461],[9081.359,23.4284],[9088.34,23.5079],[9095.322,23.628],[9102.303,23.8262],[9109.284,24.0692],[9116.266,24.3233],[9123.247,24.5551],[9130.228,24.7254],[9137.21,24.8288],[9144.191,24.8818],[9151.172,24.9014],[9158.154,24.9042],[9262.873,24.9042],[9269.665,24.9112],[9276.456,24.9318],[9283.248,24.9651],[9290.039,25.0102],[9296.83,25.0663],[9303.622,25.1323],[9310.413,25.2076],[9317.205,25.2911],[9323.996,25.3821],[9330.787,25.4797],[9337.579,25.5829],[9344.37,25.6909],[9351.162,25.8029],[9357.953,25.9179],[9364.744,26.0352],[9371.536,26.1537],[9378.327,26.2726],[9385.119,26.3912],[9391.91,26.5084],[9398.701,26.6234],[9405.493,26.7354],[9412.284,26.8434],[9419.076,26.9466],[9425.867,27.0442],[9432.658,27.1352],[9439.45,27.2187],[9446.241,27.294],[9453.033,27.3601],[9459.824,27.4161],[9466.615,27.4612],[9473.407,27.4945],[9480.198,27.5151],[9486.99,27.5222],[9494.747,27.4973],[9502.504,27.4264],[9510.261,27.3153],[9518.018,27.1697],[9525.775,26.9954],[9533.532,26.7982],[9541.289,26.5837],[9549.046,26.3576],[9564.56,25.8941],[9572.317,25.6681],[9580.074,25.4536],[9587.831,25.2563],[9595.588,25.082],[9603.345,24.9365],[9611.102,24.8254],[9618.859,24.7545],[9626.616,24.7296],[9651.112,24.7296],[9658.093,24.657],[9665.074,24.4839],[9672.056,24.2772],[9679.037,24.1041],[9686.018,24.0315],[9693.291,24.0441],[9700.564,24.0796],[9707.837,24.1343],[9715.109,24.2046],[9722.382,24.2869],[9729.655,24.3777],[9736.927,24.4733],[9744.2,24.57],[9751.473,24.6644],[9758.746,24.7528],[9766.018,24.8315],[9818.378,25.3551],[9826.312,25.4485],[9834.245,25.5688],[9842.178,25.7141],[9850.112,25.8822],[9858.045,26.0714],[9865.978,26.2796],[9873.911,26.5048],[9881.845,26.7451],[9889.778,26.9985],[9897.711,27.263],[9905.645,27.5368],[9913.578,27.8177],[9921.511,28.1039],[9929.445,28.3934],[9937.378,28.6841],[9945.311,28.9743],[9953.245,29.2618],[9961.178,29.5447],[9969.111,29.821],[9977.045,30.0889],[9984.978,30.3462],[9992.911,30.5911],[10062.724,32.6855],[10069.867,32.8983],[10077.01,33.1024],[10084.153,33.289],[10091.296,33.4493],[10098.439,33.5747],[10105.582,33.6563],[10112.724,33.6855],[10120.287,33.7172],[10127.851,33.805],[10135.414,33.9376],[10142.977,34.1038],[10150.54,34.2924],[10165.666,34.692],[10173.229,34.8806],[10180.792,35.0468],[10187.562,35.2119],[10194.331,35.3946],[10201.1,35.594],[10207.87,35.8093],[10214.639,36.0397],[10221.409,36.2845],[10228.178,36.5427],[10234.948,36.8136],[10241.717,37.0965],[10248.486,37.3903],[10255.256,37.6945],[10262.025,38.0081],[10268.795,38.3303],[10275.564,38.6604],[10282.333,38.9974],[10289.103,39.3407],[10295.872,39.6894],[10302.642,40.0427],[10309.411,40.3998],[10316.18,40.7598],[10322.95,41.122],[10329.719,41.4855],[10336.489,41.8496],[10343.258,42.2134],[10350.028,42.5761],[10356.797,42.937],[10363.566,43.2951],[10370.336,43.6497],[10377.105,44.0],[10383.875,44.3452],[10390.644,44.6845],[10397.413,45.0169],[10404.183,45.3419],[10410.952,45.6584],[10418.806,46.0024],[10426.66,46.3999],[10434.514,46.8412],[10442.368,47.3172],[10450.222,47.8183],[10458.076,48.3351],[10465.93,48.8582],[10473.784,49.3781],[10481.638,49.8855],[10489.492,50.3708],[10496.097,50.8005],[10502.702,51.186],[10509.307,51.5337],[10515.912,51.8498],[10522.517,52.1408],[10529.122,52.4129],[10535.727,52.6723],[10548.937,53.1786],[10555.542,53.4381],[10562.147,53.7101],[10568.752,54.0011],[10575.297,54.2302],[10581.842,54.3938],[10588.387,54.492],[10594.932,54.5247],[10600.983,54.5615],[10607.035,54.6622],[10613.087,54.8119],[10619.138,54.996],[10625.19,55.1997],[10631.242,55.4083],[10637.293,55.6071],[10643.345,55.7813],[10651.278,55.9541],[10659.211,56.154],[10667.145,56.3793],[10675.078,56.6282],[10683.011,56.8989],[10690.945,57.1897],[10698.878,57.4989],[10706.811,57.8246],[10714.745,58.1653],[10722.678,58.519],[10730.611,58.8842],[10738.545,59.2589],[10746.478,59.6415],[10754.411,60.0302],[10762.345,60.4233],[10770.278,60.819],[10778.211,61.2156],[10786.145,61.6114],[10794.078,62.0044],[10802.011,62.3932],[10809.944,62.7758],[10817.878,63.1505],[10825.811,63.5156],[10833.744,63.8694],[10841.678,64.21],[10849.611,64.5358],[10857.544,64.845],[10865.478,65.1358],[10873.411,65.4065],[10881.344,65.6554],[10889.278,65.8806],[10897.211,66.0805],[10905.144,66.2533],[10912.901,66.3998],[10920.658,66.5291],[10928.415,66.6412],[10936.172,66.736],[10943.929,66.8136],[10951.686,66.8739],[10959.443,66.917],[10967.2,66.9428],[10974.957,66.9515],[11344.967,66.9515],[11352.638,66.9461],[11360.309,66.9302],[11367.98,66.904],[11375.652,66.8678],[11383.323,66.8218],[11390.994,66.7664],[11398.665,66.7019],[11406.336,66.6284],[11414.007,66.5463],[11421.678,66.4558],[11429.349,66.3573],[11437.02,66.251],[11444.691,66.1371],[11452.363,66.016],[11460.034,65.888],[11467.705,65.7532],[11475.376,65.612],[11483.047,65.4646],[11490.718,65.3114],[11498.389,65.1526],[11506.06,64.9884],[11513.731,64.8192],[11521.402,64.6453],[11529.074,64.4668],[11536.745,64.2841],[11544.416,64.0975],[11552.087,63.9072],[11559.758,63.7135],[11567.429,63.5167],[11575.1,63.317],[11582.771,63.1148],[11590.442,62.9102],[11598.113,62.7037],[11605.785,62.4954],[11613.456,62.2856],[11621.127,62.0747],[11628.798,61.8628],[11636.469,61.6503],[11644.14,61.4374],[11651.811,61.2244],[11659.482,61.0116],[11667.153,60.7993],[11674.824,60.5877],[11682.496,60.3771],[11690.167,60.1678],[11697.838,59.9601],[11705.509,59.7542],[11713.18,59.5504],[11720.851,59.349],[11728.522,59.1502],[11736.193,58.9544],[11743.864,58.7618],[11751.535,58.5727],[11759.207,58.3873],[11766.878,58.206],[11774.549,58.029],[11782.22,57.8566],[11789.891,57.6891],[11797.562,57.5267],[11825.487,56.9682],[11832.917,56.8054],[11840.346,56.6359],[11847.775,56.4599],[11855.205,56.2777],[11862.634,56.0895],[11870.063,55.8955],[11877.492,55.6958],[11884.922,55.4909],[11892.351,55.2808],[11899.78,55.0658],[11907.21,54.8462],[11914.639,54.6221],[11922.068,54.3938],[11929.497,54.1615],[11936.927,53.9255],[11944.356,53.6859],[11951.785,53.4429],[11959.215,53.1969],[11966.644,52.9481],[11974.073,52.6966],[11981.502,52.4427],[11988.932,52.1866],[11996.361,51.9285],[12003.79,51.6688],[12011.22,51.4075],[12018.649,51.1449],[12026.078,50.8813],[12033.507,50.6168],[12040.937,50.3518],[12048.366,50.0863],[12055.795,49.8208],[12063.225,49.5553],[12070.654,49.29],[12078.083,49.0254],[12085.512,48.7614],[12092.942,48.4985],[12100.371,48.2368],[12107.8,47.9765],[12115.23,47.7178],[12122.659,47.461],[12130.088,47.2064],[12137.518,46.954],[12144.947,46.7043],[12152.376,46.4573],[12159.805,46.2133],[12167.235,45.9726],[12174.992,45.7562],[12182.749,45.5685],[12190.506,45.4038],[12198.263,45.2563],[12206.02,45.1203],[12221.534,44.8598],[12229.291,44.7238],[12237.048,44.5763],[12244.981,44.4314],[12252.914,44.3115],[12260.848,44.2125],[12268.781,44.1305],[12276.714,44.0617],[12284.648,44.002],[12292.581,43.9476],[12300.514,43.8945],[12308.448,43.8387],[12316.381,43.7764],[12324.314,43.7037],[12505.829,41.8885],[12513.796,41.8328],[12521.764,41.8235],[12529.732,41.8586],[12537.7,41.9361],[12545.668,42.054],[12553.635,42.2103],[12561.603,42.4028],[12569.571,42.6296],[12577.539,42.8886],[12585.507,43.1778],[12593.474,43.4952],[12601.442,43.8388],[12609.41,44.2064],[12617.378,44.5961],[12625.346,45.0058],[12633.313,45.4335],[12641.281,45.8772],[12649.249,46.3348],[12657.217,46.8044],[12665.185,47.2837],[12673.153,47.771],[12681.12,48.264],[12689.088,48.7608],[12697.056,49.2593],[12705.024,49.7575],[12712.992,50.2534],[12720.959,50.7449],[12728.927,51.23],[12736.895,51.7067],[12744.863,52.1729],[12752.831,52.6266],[12760.798,53.0658],[12768.766,53.4884],[12776.734,53.8924],[12784.702,54.2757],[12792.67,54.6364],[12800.637,54.9724],[12808.605,55.2817],[12816.573,55.5622],[12824.541,55.8119],[12832.509,56.0287],[12840.476,56.2107],[12848.444,56.3558],[12856.412,56.4619],[12864.38,56.5271],[12872.348,56.5493],[12907.254,56.5493],[12915.011,56.538],[12922.768,56.505],[12930.525,56.4516],[12938.282,56.379],[12946.039,56.2886],[12953.796,56.1816],[12961.553,56.0592],[12969.31,55.9228],[12977.067,55.7736],[12984.824,55.6129],[12992.581,55.442],[13000.339,55.2622],[13008.096,55.0747],[13015.853,54.8808],[13023.61,54.6819],[13031.367,54.4791],[13039.124,54.2737],[13054.638,53.8604],[13062.395,53.655],[13070.152,53.4522],[13077.909,53.2533],[13085.666,53.0594],[13093.423,52.8719],[13101.18,52.6921],[13108.937,52.5212],[13116.694,52.3605],[13308.68,48.5208],[13316.372,48.3583],[13324.065,48.1794],[13331.757,47.9855],[13339.449,47.7779],[13347.142,47.5581],[13354.834,47.3273],[13362.526,47.087],[13370.218,46.8385],[13377.911,46.5831],[13385.603,46.3223],[13393.295,46.0574],[13400.988,45.7898],[13416.372,45.2518],[13424.065,44.9841],[13431.757,44.7192],[13439.449,44.4584],[13447.142,44.2031],[13454.834,43.9546],[13462.526,43.7142],[13470.218,43.4835],[13477.911,43.2636],[13485.603,43.0561],[13493.295,42.8622],[13500.988,42.6833],[13508.68,42.5208],[13648.306,39.7283],[13656.201,39.5929],[13664.096,39.5013],[13671.991,39.4514],[13679.885,39.4413],[13687.78,39.4691],[13695.675,39.5327],[13703.57,39.6303],[13711.464,39.7597],[13719.359,39.9192],[13727.254,40.1066],[13735.148,40.32],[13743.043,40.5575],[13750.938,40.8171],[13758.833,41.0968],[13766.727,41.3947],[13774.622,41.7087],[13782.517,42.037],[13790.412,42.3775],[13798.306,42.7283],[13806.201,43.0873],[13814.096,43.4528],[13821.991,43.8226],[13829.885,44.1948],[13837.78,44.5674],[13845.675,44.9386],[13853.57,45.3062],[13861.464,45.6683],[13869.359,46.023],[13877.254,46.3684],[13885.148,46.7023],[13893.043,47.0229],[13900.938,47.3282],[13908.833,47.6162],[13916.727,47.885],[13924.622,48.1325],[13932.517,48.3569],[13940.412,48.5561],[13948.306,48.7283],[13956.063,48.8748],[13963.82,49.0041],[13971.577,49.1161],[13979.334,49.2109],[13987.091,49.2885],[13994.848,49.3488],[14002.605,49.3919],[14010.363,49.4178],[14018.12,49.4264],[14255.484,49.4264],[14263.177,49.415],[14270.869,49.3827],[14278.561,49.3322],[14286.254,49.2662],[14293.946,49.1874],[14301.638,49.0987],[14309.33,49.0026],[14317.023,48.902],[14324.715,48.7996],[14332.407,48.6981],[14340.1,48.6003],[14347.792,48.5088],[14355.484,48.4264],[14362.964,48.331],[14370.444,48.1974],[14377.924,48.0303],[14385.404,47.8341],[14392.884,47.6135],[14400.364,47.3731],[14407.844,47.1174],[14415.324,46.851],[14422.804,46.5785],[14430.284,46.3045],[14437.764,46.0336],[14445.244,45.7702],[14452.724,45.5191],[14460.204,45.2848],[14630.961,40.1621],[14637.506,39.9944],[14644.051,39.8676],[14650.596,39.7571],[14657.141,39.6385],[14664.641,39.4976],[14672.141,39.3736],[14679.641,39.2649],[14687.141,39.1697],[14694.641,39.0862],[14702.141,39.0127],[14709.641,38.9474],[14717.141,38.8885],[14724.641,38.8343],[14732.141,38.783],[14739.641,38.7329],[14747.141,38.6822],[14754.641,38.6292],[14762.141,38.5721],[14769.641,38.5091],[14777.141,38.4385],[14784.122,38.2969],[14791.104,38.0506],[14798.085,37.7578],[14805.066,37.4766],[14812.048,37.2652],[14819.029,37.1818],[14871.389,37.1818],[14878.869,37.1612],[14886.349,37.1025],[14893.829,37.0101],[14901.309,36.8887],[14908.789,36.743],[14916.269,36.5773],[14923.749,36.3964],[14931.229,36.2049],[14938.709,36.0072],[14946.189,35.808],[14953.669,35.6118],[14961.149,35.4233],[14968.629,35.247],[14976.109,35.0874],[14982.654,34.887],[14989.199,34.5966],[14995.744,34.2898],[15002.289,34.0403],[15010.046,33.8238],[15017.803,33.6361],[15025.56,33.4714],[15033.317,33.3239],[15041.074,33.1879],[15056.588,32.9275],[15064.345,32.7915],[15072.102,32.644],[15079.083,32.4792],[15086.064,32.2754],[15093.046,32.0492],[15100.027,31.8174],[15107.008,31.5968],[15114.984,31.3558],[15122.96,31.1114],[15130.936,30.8638],[15138.912,30.6128],[15146.888,30.3587],[15154.864,30.1014],[15162.84,29.841],[15170.816,29.5775],[15178.792,29.3111],[15186.768,29.0417],[15194.744,28.7694],[15202.72,28.4944],[15210.696,28.2165],[15218.672,27.936],[15226.648,27.6528],[15234.624,27.367],[15242.6,27.0786],[15250.576,26.7878],[15258.552,26.4945],[15266.528,26.1989],[15274.504,25.9009],[15282.48,25.6007],[15290.456,25.2982],[15298.432,24.9936],[15306.408,24.6869],[15314.383,24.3781],[15322.359,24.0673],[15330.335,23.7546],[15338.311,23.4401],[15346.287,23.1237],[15354.263,22.8055],[15362.239,22.4856],[15370.215,22.1641],[15378.191,21.8409],[15386.167,21.5162],[15394.143,21.19],[15402.119,20.8624],[15410.095,20.5334],[15418.071,20.203],[15426.047,19.8714],[15434.023,19.5386],[15441.999,19.2046],[15449.975,18.8695],[15457.951,18.5333],[15465.927,18.1962],[15473.903,17.8581],[15481.879,17.5191],[15489.855,17.1793],[15497.831,16.8387],[15505.807,16.4974],[15513.783,16.1554],[15521.759,15.8129],[15529.735,15.4698],[15537.711,15.1261],[15545.687,14.7821],[15553.662,14.4376],[15561.638,14.0928],[15569.614,13.7478],[15577.59,13.4025],[15585.566,13.057],[15593.542,12.7115],[15609.494,12.0202],[15617.47,11.6747],[15625.446,11.3292],[15633.422,10.9839],[15641.398,10.6389],[15649.374,10.2941],[15657.35,9.9496],[15665.326,9.6056],[15673.302,9.2619],[15681.278,8.9188],[15689.254,8.5762],[15697.23,8.2343],[15705.206,7.893],[15713.182,7.5524],[15721.158,7.2126],[15729.134,6.8736],[15737.11,6.5355],[15745.086,6.1984],[15753.062,5.8622],[15761.038,5.5271],[15769.014,5.1931],[15776.99,4.8603],[15784.966,4.5287],[15792.942,4.1983],[15800.917,3.8693],[15808.893,3.5417],[15816.869,3.2155],[15824.845,2.8908],[15832.821,2.5676],[15840.797,2.2461],[15848.773,1.9262],[15855.755,1.5995],[15862.736,1.2113],[15869.717,0.812],[15876.699,0.4517],[15883.68,0.1809],[15891.16,-0.0329],[15898.64,-0.2252],[15906.12,-0.3962],[15913.6,-0.5458],[15921.08,-0.674],[15928.56,-0.7808],[15936.04,-0.8663],[16075.666,-2.2626],[16082.647,-2.3751],[16089.629,-2.5574],[16096.61,-2.7862],[16110.573,-3.2904],[16117.554,-3.5192],[16124.826,-3.693],[16132.098,-3.794],[16139.371,-3.8465],[16153.915,-3.903],[16161.187,-3.9556],[16168.33,-4.0649],[16175.473,-4.2384],[16182.616,-4.4585],[16189.759,-4.7078],[16196.901,-4.9687],[16204.044,-5.2238],[16211.187,-5.4556],[16218.169,-5.6399],[16225.15,-5.7851],[16232.131,-5.908],[16239.112,-6.0252],[16246.094,-6.1537],[16253.851,-6.3172],[16261.608,-6.4965],[16269.365,-6.6902],[16277.122,-6.8968],[16284.879,-7.1149],[16292.636,-7.3431],[16300.393,-7.5799],[16308.15,-7.8239],[16315.907,-8.0736],[16323.664,-8.3276],[16331.421,-8.5845],[16346.935,-9.1011],[16354.692,-9.358],[16362.449,-9.612],[16370.206,-9.8617],[16377.963,-10.1057],[16385.72,-10.3425],[16392.863,-10.5757],[16400.006,-10.841],[16407.149,-11.1297],[16414.292,-11.4329],[16421.434,-11.7419],[16428.577,-12.048],[16435.72,-12.3425],[16442.701,-12.5847],[16449.683,-12.7642],[16456.664,-12.8981],[16463.645,-13.0036],[16470.627,-13.0976],[16477.608,-13.1973],[16484.589,-13.3199],[16492.069,-13.4592],[16499.549,-13.5794],[16507.029,-13.6828],[16514.509,-13.7717],[16521.989,-13.8484],[16529.469,-13.9152],[16536.949,-13.9744],[16544.429,-14.0282],[16551.909,-14.0789],[16559.389,-14.1289],[16566.869,-14.1805],[16574.349,-14.2358],[16581.829,-14.2972],[16589.309,-14.3671],[16595.127,-14.4899],[16606.762,-14.8907],[16612.074,-15.04],[16622.698,-15.2572],[16633.322,-15.5287],[16638.634,-15.6237],[16646.567,-15.7096],[16654.5,-15.806],[16662.434,-15.9089],[16670.367,-16.0145],[16678.3,-16.1187],[16686.234,-16.2177],[16694.167,-16.3075],[16702.1,-16.3843],[16710.033,-16.4439],[16717.967,-16.4826],[16725.9,-16.4964],[17026.997,-16.4964],[17034.477,-16.5758],[17041.957,-16.7895],[17049.437,-17.1009],[17056.917,-17.4734],[17064.397,-17.8702],[17071.877,-18.2549],[17079.357,-18.5908],[17085.76,-18.9098],[17092.163,-19.2381],[17098.566,-19.5754],[17104.969,-19.921],[17111.373,-20.2747],[17117.776,-20.6359],[17124.179,-21.0041],[17130.582,-21.3789],[17136.985,-21.7599],[17143.389,-22.1465],[17149.792,-22.5384],[17156.195,-22.935],[17162.598,-23.3359],[17169.001,-23.7406],[17175.405,-24.1488],[17181.808,-24.5598],[17188.211,-24.9733],[17194.614,-25.3888],[17201.017,-25.8058],[17207.42,-26.2239],[17213.824,-26.6426],[17220.227,-27.0614],[17226.63,-27.48],[17233.033,-27.8977],[17239.436,-28.3143],[17245.84,-28.7292],[17252.243,-29.1419],[17258.646,-29.552],[17265.049,-29.959],[17271.452,-30.3625],[17277.856,-30.7621],[17284.259,-31.1571],[17291.24,-31.4849],[17298.221,-31.7777],[17305.203,-32.0473],[17319.165,-32.5631],[17326.147,-32.8327],[17334.08,-33.129],[17342.013,-33.386],[17349.947,-33.6076],[17357.88,-33.7978],[17365.813,-33.9604],[17373.747,-34.0994],[17381.68,-34.2187],[17389.613,-34.3223],[17397.547,-34.4141],[17405.48,-34.498],[17413.413,-34.578],[17420.394,-34.6227],[17427.376,-34.6282],[17434.357,-34.6115],[17441.338,-34.5892],[17448.32,-34.578],[17454.865,-34.5371],[17467.955,-34.3571],[17474.5,-34.3162],[17481.643,-34.3351],[17488.785,-34.3862],[17495.928,-34.4605],[17503.071,-34.5494],[17510.214,-34.6442],[17517.357,-34.736],[17524.5,-34.8162],[17532.257,-34.9263],[17540.014,-35.0939],[17547.771,-35.3075],[17555.528,-35.5555],[17563.285,-35.8265],[17578.799,-36.3915],[17586.556,-36.6625],[17594.313,-36.9106],[17601.793,-37.1453],[17609.273,-37.3991],[17616.753,-37.6696],[17624.233,-37.9547],[17631.713,-38.252],[17639.193,-38.5592],[17646.673,-38.8741],[17654.153,-39.1943],[17661.633,-39.5175],[17669.113,-39.8415],[17676.593,-40.164],[17684.073,-40.4827],[17691.553,-40.7952],[17699.033,-41.0994],[17706.014,-41.4],[17712.995,-41.7354],[17719.977,-42.0942],[17733.939,-42.835],[17740.92,-43.1938],[17748.774,-43.5566],[17756.628,-43.8661],[17764.482,-44.1315],[17772.336,-44.3624],[17780.19,-44.5682],[17788.044,-44.7583],[17795.898,-44.9421],[17803.752,-45.129],[17811.606,-45.3285],[17819.46,-45.55],[17827.076,-45.7652],[17834.692,-45.9566],[17842.308,-46.1278],[17849.924,-46.2826],[17857.54,-46.4249],[17865.156,-46.5583],[17872.772,-46.6867],[17880.388,-46.8138],[17888.004,-46.9435],[17895.62,-47.0795],[17903.236,-47.2255],[17910.754,-47.3701],[17918.273,-47.5031],[17925.791,-47.6245],[17933.309,-47.7344],[17940.828,-47.8327],[17948.346,-47.9195],[17955.864,-47.9947],[17963.383,-48.0583],[17970.901,-48.1103],[17978.42,-48.1508],[17985.938,-48.1797],[17993.456,-48.1971],[18000.975,-48.2029],[18100.563,-48.2029],[18106.58,-48.2334],[18112.598,-48.3178],[18118.615,-48.4453],[18124.633,-48.6051],[18130.65,-48.7864],[18142.685,-49.1707],[18148.703,-49.352],[18154.72,-49.5119],[18161.701,-49.682],[18168.683,-49.8958],[18175.664,-50.1271],[18182.645,-50.3496],[18190.453,-50.5919],[18198.261,-50.8492],[18206.069,-51.1205],[18213.878,-51.4042],[18221.686,-51.6993],[18229.494,-52.0042],[18237.302,-52.3178],[18245.11,-52.6388],[18252.918,-52.9659],[18260.726,-53.2976],[18268.534,-53.6329],[18276.342,-53.9703],[18284.15,-54.3086],[18291.958,-54.6464],[18299.766,-54.9825],[18307.574,-55.3156],[18315.382,-55.6444],[18323.19,-55.9675],[18330.998,-56.2837],[18337.98,-56.4854],[18351.942,-56.7026],[18359.36,-56.8036],[18366.778,-56.818],[18374.195,-56.7582],[18381.613,-56.6367],[18389.03,-56.4657],[18396.448,-56.2576],[18403.866,-56.0247],[18418.701,-55.5343],[18426.119,-55.3015],[18433.536,-55.0934],[18440.954,-54.9224],[18447.935,-54.7401],[18454.917,-54.488],[18461.898,-54.1893],[18475.861,-53.5455],[18482.842,-53.2469],[18535.202,-51.1525],[18546.837,-50.5836],[18552.655,-50.4543],[18560.634,-50.3697],[18568.612,-50.1417],[18576.591,-49.8095],[18584.57,-49.4122],[18592.548,-48.9889],[18600.527,-48.5785],[18608.506,-48.2203],[18695.772,-44.7297],[18703.252,-44.4205],[18710.732,-44.0946],[18718.212,-43.7565],[18725.692,-43.4107],[18733.172,-43.0619],[18740.652,-42.7146],[18748.132,-42.3735],[18755.612,-42.043],[18763.092,-41.7277],[18770.572,-41.4324],[18778.052,-41.1614],[18785.532,-40.9194],[18793.012,-40.7111],[18800.492,-40.5409],[18807.822,-40.3708],[18815.153,-40.1773],[18822.483,-39.9955],[18829.813,-39.8606],[18837.144,-39.8078],[18887.144,-39.8078],[18894.76,-39.8343],[18902.376,-39.9085],[18909.992,-40.0231],[18917.608,-40.1704],[18925.224,-40.3428],[18932.84,-40.5329],[18940.456,-40.7331],[18948.072,-40.9357],[18955.688,-41.1334],[18963.304,-41.3184],[18970.92,-41.4833],[18978.483,-41.5884],[18986.046,-41.6178],[18993.609,-41.5968],[19008.735,-41.5044],[19016.298,-41.4833],[19024.231,-41.4558],[19032.165,-41.3784],[19040.098,-41.2591],[19048.031,-41.1057],[19055.965,-40.926],[19063.898,-40.728],[19071.831,-40.5195],[19079.765,-40.3084],[19087.698,-40.1026],[19095.631,-39.9098],[19103.565,-39.738],[19110.707,-39.5223],[19117.85,-39.1957],[19124.993,-38.8109],[19132.136,-38.4202],[19139.279,-38.0762],[19146.422,-37.8313],[19153.565,-37.738],[19160.707,-37.7934],[19167.85,-37.9363],[19174.993,-38.1316],[19182.136,-38.3444],[19189.279,-38.5398],[19196.422,-38.6826],[19203.565,-38.738],[19429.541,-38.738],[19436.208,-38.701],[19449.541,-38.538],[19536.808,-37.6653],[19544.741,-37.5722],[19552.674,-37.4542],[19560.608,-37.3152],[19568.541,-37.1592],[19576.474,-36.99],[19584.408,-36.8117],[19592.341,-36.6281],[19600.274,-36.4432],[19608.208,-36.261],[19616.141,-36.0852],[19624.074,-35.92],[19631.217,-35.7582],[19638.36,-35.5643],[19645.503,-35.3471],[19652.646,-35.1154],[19659.789,-34.8777],[19666.931,-34.6431],[19674.074,-34.42],[19682.008,-34.1683],[19689.941,-33.8916],[19697.874,-33.5939],[19705.808,-33.2792],[19713.741,-32.9514],[19721.674,-32.6144],[19729.607,-32.2721],[19737.541,-31.9286],[19745.474,-31.5876],[19753.407,-31.2533],[19761.341,-30.9294],[19769.274,-30.5983],[19777.207,-30.2422],[19785.141,-29.8652],[19793.074,-29.4712],[19801.007,-29.064],[19808.941,-28.6477],[19816.874,-28.2261],[19824.807,-27.8032],[19832.741,-27.383],[19840.674,-26.9693],[19848.607,-26.566],[19855.274,-26.1957],[19868.607,-25.366],[19876.461,-24.9025],[19884.315,-24.4534],[19892.169,-24.0177],[19900.023,-23.5942],[19907.877,-23.1816],[19915.731,-22.7789],[19923.585,-22.3849],[19931.439,-21.9983],[19939.293,-21.6179],[19947.147,-21.2427],[19955.001,-20.8714],[19962.855,-20.5029],[19970.709,-20.1359],[19978.563,-19.7693],[19986.417,-19.4019],[19994.271,-19.0326],[20002.125,-18.6601],[20009.979,-18.2833],[20017.833,-17.901],[20025.687,-17.5121],[20033.513,-17.154],[20041.339,-16.8596],[20049.165,-16.6244],[20056.991,-16.4439],[20064.817,-16.3137],[20072.643,-16.2294],[20080.469,-16.1865],[20088.296,-16.1806],[20096.122,-16.2072],[20103.948,-16.262],[20111.774,-16.3404],[20119.6,-16.438],[20127.426,-16.5504],[20135.252,-16.6732],[20143.078,-16.8019],[20150.904,-16.9321],[20158.73,-17.0594],[20166.556,-17.1792],[20174.383,-17.2872],[20182.209,-17.3789],[20190.035,-17.4499],[20197.861,-17.4958],[20205.687,-17.5121],[20213.62,-17.4432],[20221.553,-17.2498],[20229.487,-16.9515],[20237.42,-16.5679],[20245.353,-16.1188],[20253.287,-15.6238],[20261.22,-15.1026],[20269.153,-14.5748],[20277.087,-14.0601],[20285.02,-13.5782],[20292.953,-13.1487],[20300.887,-12.7404],[20308.82,-12.3102],[20316.753,-11.8604],[20324.687,-11.3931],[20332.62,-10.9104],[20340.553,-10.4147],[20348.487,-9.908],[20356.42,-9.3926],[20364.353,-8.8706],[20372.286,-8.3443],[20388.153,-7.2873],[20396.086,-6.7609],[20404.02,-6.239],[20411.953,-5.7235],[20419.886,-5.2169],[20427.82,-4.7211],[20435.753,-4.2385],[20443.686,-3.7712],[20451.62,-3.3213],[20459.553,-2.8912],[20467.486,-2.4828],[20475.42,-2.0986],[20483.353,-1.7405],[20491.286,-1.4109],[20499.22,-1.1118],[20507.153,-0.8455],[20515.086,-0.6142],[20523.019,-0.4201],[20530.953,-0.2653],[20538.886,-0.152],[20546.819,-0.0824],[20554.753,-0.0588],[21457.64,-0.0588],[21465.535,-0.0583],[21473.429,-0.0569],[21481.324,-0.0548],[21489.219,-0.052],[21497.114,-0.0487],[21505.008,-0.0449],[21512.903,-0.0407],[21520.798,-0.0363],[21528.693,-0.0317],[21536.587,-0.0271],[21544.482,-0.0225],[21552.377,-0.0181],[21560.272,-0.0139],[21568.166,-0.0101],[21576.061,-0.0067],[21583.956,-0.0039],[21591.85,-0.0018],[21599.745,-0.0005],[21607.64,0.0],[22129.813,0.0]]},
"road/street-1": {"copyright":"(C) 2005 by Charalampos Alexopoulos","len":3823.043,"segs":[[250.0,0.0],[3.953,0.0111111],[3.953,0.0109325],[3.953,0.0107595],[3.953,0.0105919],[3.953,0.0104294],[3.953,0.0102719],[3.953,0.010119],[3.953,0.00997067],[3.953,0.00982659],[3.953,0.00968661],[3.953,0.00955056],[3.953,0.00941828],[3.953,0.00928962],[3.953,0.00916442],[3.953,0.00904255],[3.953,0.00892388],[3.953,0.00880829],[3.953,0.00869565],[3.953,-0.00869565],[3.953,-0.00880829],[3.953,-0.00892388],[3.953,-0.00904255],[3.953,-0.00916442],[3.953,-0.00928962],[3.953,-0.00941828],[3.953,-0.00955056],[3.953,-0.00968661],[3.953,-0.00982659],[3.953,-0.00997067],[3.953,-0.010119],[3.953,-0.0102719],[3.953,-0.0104294],[3.953,-0.0105919],[3.953,-0.0107595],[3.953,-0.0109325],[3.953,-0.0111111],[3.625,0.00769231],[3.625,0.00792453],[3.625,0.00817121],[3.625,0.00843373],[3.625,0.00871369],[3.625,0.00901288],[3.625,0.00933333],[3.625,0.00967742],[3.625,0.0100478],[3.625,0.0104478],[3.625,0.0108808],[3.625,0.0113514],[3.625,0.0118644],[3.625,0.012426],[3.625,0.0130435],[3.625,0.0137255],[3.625,0.0144828],[3.625,0.0153285],[3.625,0.0162791],[3.625,0.0173554],[3.625,0.0185841],[3.625,0.02],[270.0,0.0],[61.436,-0.025],[80.0,0.0],[62.832,0.025],[90.0,0.0],[3.964,-0.0285714],[3.964,-0.0282828],[3.964,-0.028],[3.964,-0.0277228],[3.964,-0.027451],[3.964,-0.0271845],[3.964,-0.0269231],[3.964,-0.0266667],[3.964,-0.0264151],[3.964,-0.0261682],[3.964,-0.0259259],[3.964,-0.0256881],[3.964,-0.0254545],[3.964,-0.0252252],[3.964,-0.025],[230.0,0.0],[3.526,0.0222222],[3.526,0.023301],[3.526,0.0244898],[3.526,0.0258065],[3.526,0.0272727],[3.526,0.0289157],[3.526,0.0307692],[3.526,0.0328767],[3.526,0.0352941],[3.526,0.0380952],[3.526,0.0413793],[3.526,0.045283],[3.526,0.05],[3.588,-0.04],[3.588,-0.0373333],[3.588,-0.035],[3.588,-0.0329412],[3.588,-0.0311111],[3.588,-0.0294737],[3.588,-0.028],[3.588,-0.0266667],[3.588,-0.0254545],[3.588,-0.0243478],[3.588,-0.0233333],[3.588,-0.0224],[3.588,-0.0215385],[3.588,-0.0207407],[3.588,-0.02],[90.0,0.0],[3.896,-0.025],[3.896,-0.0254902],[3.896,-0.026],[3.896,-0.0265306],[3.896,-0.0270833],[3.896,-0.0276596],[3.896,-0.0282609],[3.896,-0.0288889],[3.896,-0.0295455],[3.896,-0.0302326],[3.896,-0.0309524],[3.896,-0.0317073],[3.896,-0.0325],[3.896,-0.0333333],[280.0,0.0],[3.954,-0.005],[3.954,-0.00500695],[3.954,-0.00501393],[3.954,-0.00502092],[3.954,-0.00502793],[3.954,-0.00503497],[3.954,-0.00504202],[3.954,-0.00504909],[3.954,-0.00505618],[3.954,-0.00506329],[3.954,-0.00507042],[3.954,-0.00507757],[3.954,-0.00508475],[3.954,-0.00509194],[3.954,-0.00509915],[3.954,-0.00510638],[3.954,-0.00511364],[3.954,-0.00512091],[3.954,-0.00512821],[3.954,-0.00513552],[3.954,-0.00514286],[3.954,-0.00515021],[3.954,-0.00515759],[3.954,-0.00516499],[3.954,-0.00517241],[3.954,-0.00517986],[3.954,-0.00518732],[3.954,-0.00519481],[3.954,-0.00520231],[3.954,-0.00520984],[3.954,-0.00521739],[3.954,-0.00522496],[3.954,-0.00523256],[3.954,-0.00524017],[3.954,-0.00524781],[3.954,-0.00525547],[3.954,-0.00526316],[810.0,0.0],[3.753,-0.0333333],[3.753,-0.0346667],[3.753,-0.0361111],[3.753,-0.0376812],[3.753,-0.0393939],[3.753,-0.0412698],[3.753,-0.0433333],[3.753,-0.045614],[3.753,-0.0481481],[3.753,-0.0509804],[3.753,-0.0541667],[3.753,-0.0577778],[3.753,-0.0619048],[3.753,-0.0666667],[70.0,0.0],[78.54,0.00666667],[40.0,0.0],[60.039,0.025],[3.767,0.00165563],[3.767,0.00168199],[3.767,0.00170921],[3.767,0.00173732],[3.767,0.00176637],[3.767,0.00179641],[3.767,0.00182749],[3.767,0.00185966],[3.767,0.00189298],[3.767,0.00192753],[3.767,0.00196335],[3.767,0.00200053],[3.767,0.00203915],[3.767,0.00207929],[3.767,0.00212104],[3.767,0.0021645],[3.767,0.00220978],[3.767,0.002257],[3.767,0.00230627],[3.767,0.00235775],[3.767,0.00241158],[3.767,0.00246792],[3.767,0.00252695],[3.767,0.00258889],[3.767,0.00265393],[3.767,0.00272232],[3.767,0.00279434],[3.767,0.00287026],[3.767,0.00295043],[3.767,0.00303521],[3.767,0.003125],[3.787,0.0015873],[3.787,0.00161206],[3.787,0.00163761],[3.787,0.00166398],[3.787,0.00169122],[3.787,0.00171936],[3.787,0.00174845],[3.787,0.00177854],[3.787,0.00180969],[3.787,0.00184195],[3.787,0.00187538],[3.787,0.00191004],[3.787,0.00194601],[3.787,0.00198337],[3.787,0.00202218],[3.787,0.00206254],[3.787,0.00210455],[3.787,0.0021483],[3.787,0.00219391],[3.787,0.0022415],[3.787,0.0022912],[3.787,0.00234316],[3.787,0.00239753],[3.787,0.00245447],[3.787,0.00251419],[3.787,0.00257689],[3.787,0.0026428],[3.787,0.00271216],[3.787,0.00278527],[3.787,0.00286242],[3.787,0.00294397],[3.787,0.0030303],[3.645,-0.00833333],[3.645,-0.00861244],[3.645,-0.00891089],[3.645,-0.00923077],[3.645,-0.00957447],[3.645,-0.00994475],[3.645,-0.0103448],[3.645,-0.0107784],[3.645,-0.01125],[3.645,-0.0117647],[3.645,-0.0123288],[3.645,-0.0129496],[3.645,-0.0136364],[3.645,-0.0144],[3.645,-0.0152542],[3.645,-0.0162162],[3.645,-0.0173077],[3.645,-0.0185567],[3.645,-0.02],[137.23,0.0],[3.835,-0.038258],[3.835,-0.0379466],[3.835,-0.0376401],[3.835,-0.0373386],[3.835,-0.0370419],[3.835,-0.0367499],[3.835,-0.0364624],[3.835,-0.0361794],[3.835,-0.0359007],[3.835,-0.0356263],[3.835,-0.0353561],[3.835,-0.0350899],[3.835,-0.0348277],[3.835,-0.0345694],[3.835,-0.0343149],[3.835,-0.0340641],[3.835,-0.033817],[3.835,-0.0335734],[3.835,-0.0333333],[198.29,0.0]],"turn":-6.28319,"width":14.0,"z":[[0.0,0.0],[150.0,0.0],[166.667,-0.0741],[183.333,-0.2593],[216.667,-0.7407],[233.333,-0.9259],[250.0,-1.0],[253.953,-1.0045],[257.907,-1.0171],[261.86,-1.037],[265.813,-1.0631],[269.767,-1.0943],[273.72,-1.1296],[277.673,-1.168],[281.627,-1.2085],[289.533,-1.2915],[293.487,-1.332],[297.44,-1.3704],[301.394,-1.4057],[305.347,-1.4369],[309.3,-1.463],[313.254,-1.4829],[317.207,-1.4955],[321.16,-1.5],[325.114,-1.4866],[329.067,-1.4486],[333.02,-1.3889],[336.974,-1.3107],[340.927,-1.2171],[344.88,-1.1111],[348.834,-0.9959],[352.787,-0.8745],[360.694,-0.6255],[364.647,-0.5041],[368.6,-0.3889],[372.554,-0.2829],[376.507,-0.1893],[380.46,-0.1111],[384.414,-0.0514],[388.367,-0.0134],[392.321,0.0],[395.946,0.009],[399.571,0.0349],[403.197,0.0761],[406.822,0.1307],[410.448,0.1972],[414.073,0.2739],[417.699,0.3589],[421.324,0.4508],[424.95,0.5477],[428.575,0.648],[435.826,0.852],[439.451,0.9523],[443.077,1.0492],[446.702,1.1411],[450.328,1.2261],[453.953,1.3028],[457.579,1.3693],[461.204,1.4239],[464.829,1.4651],[468.455,1.491],[472.08,1.5],[481.366,1.5292],[490.652,1.6108],[499.937,1.7362],[509.223,1.8965],[518.509,2.0831],[527.795,2.2872],[546.366,2.7128],[555.652,2.9169],[564.937,3.1035],[574.223,3.2638],[583.509,3.3892],[592.795,3.4708],[602.08,3.5],[619.58,3.543],[637.08,3.6562],[654.58,3.8164],[689.58,4.1836],[707.08,4.3438],[724.58,4.457],[742.08,4.5],[803.516,4.5],[812.405,4.4829],[821.294,4.4369],[830.183,4.3704],[839.071,4.2915],[847.96,4.2085],[856.849,4.1296],[865.738,4.0631],[874.627,4.0171],[883.516,4.0],[887.443,3.9888],[891.37,3.957],[895.297,3.9077],[899.224,3.8438],[903.151,3.7681],[907.078,3.6836],[911.005,3.5933],[918.859,3.4067],[922.786,3.3164],[926.713,3.2319],[930.64,3.1562],[934.567,3.0923],[938.494,3.043],[942.421,3.0112],[946.348,3.0],[976.348,3.0],[984.919,3.0277],[993.491,3.0991],[1002.062,3.1968],[1010.633,3.3032],[1019.205,3.4009],[1027.776,3.4723],[1036.348,3.5],[1040.312,3.5064],[1044.276,3.5243],[1048.239,3.552],[1052.203,3.5877],[1056.167,3.6296],[1060.131,3.676],[1064.095,3.725],[1068.059,3.775],[1072.023,3.824],[1075.987,3.8704],[1079.951,3.9123],[1083.914,3.948],[1087.878,3.9757],[1091.842,3.9936],[1095.806,4.0],[1105.389,4.0041],[1114.973,4.0157],[1124.556,4.0344],[1134.139,4.0593],[1143.723,4.0897],[1153.306,4.125],[1162.889,4.1645],[1172.473,4.2074],[1182.056,4.2531],[1191.639,4.3009],[1201.223,4.3501],[1220.389,4.4499],[1229.973,4.4991],[1239.556,4.5469],[1249.139,4.5926],[1258.723,4.6355],[1268.306,4.675],[1277.889,4.7103],[1287.473,4.7407],[1297.056,4.7656],[1306.639,4.7843],[1316.223,4.7959],[1325.806,4.8],[1329.332,4.8067],[1332.858,4.8255],[1336.384,4.8541],[1339.91,4.8903],[1343.436,4.932],[1346.961,4.977],[1350.487,5.023],[1354.013,5.068],[1357.539,5.1097],[1361.065,5.1459],[1364.591,5.1745],[1368.117,5.1933],[1371.643,5.2],[1375.23,5.2025],[1378.818,5.2097],[1382.406,5.2208],[1385.994,5.2351],[1389.582,5.2519],[1393.17,5.2704],[1396.758,5.29],[1400.346,5.31],[1403.934,5.3296],[1407.522,5.3481],[1411.11,5.3649],[1414.698,5.3792],[1418.286,5.3903],[1421.874,5.3975],[1425.462,5.4],[1434.462,5.4112],[1443.462,5.4416],[1452.462,5.4864],[1461.462,5.5408],[1479.462,5.6592],[1488.462,5.7136],[1497.462,5.7584],[1506.462,5.7888],[1515.462,5.8],[1519.358,5.7942],[1523.254,5.7778],[1527.15,5.7528],[1531.046,5.7207],[1534.942,5.6834],[1538.837,5.6426],[1546.629,5.5574],[1550.525,5.5166],[1554.421,5.4793],[1558.317,5.4472],[1562.213,5.4222],[1566.109,5.4058],[1570.005,5.4],[1588.672,5.414],[1607.339,5.4535],[1626.005,5.5144],[1644.672,5.5929],[1663.339,5.6852],[1682.005,5.7872],[1700.672,5.8951],[1719.339,6.0049],[1738.005,6.1128],[1756.672,6.2148],[1775.339,6.3071],[1794.005,6.3856],[1812.672,6.4465],[1831.339,6.486],[1850.005,6.5],[1853.96,6.4914],[1857.914,6.4662],[1861.868,6.4254],[1865.823,6.3699],[1869.777,6.3006],[1873.732,6.2186],[1877.686,6.1247],[1881.64,6.0199],[1885.595,5.9051],[1889.549,5.7814],[1893.503,5.6496],[1897.458,5.5107],[1901.412,5.3656],[1905.367,5.2153],[1909.321,5.0608],[1913.275,4.9029],[1917.23,4.7427],[1921.184,4.5811],[1925.138,4.4189],[1929.093,4.2573],[1933.047,4.0971],[1937.002,3.9392],[1940.956,3.7847],[1944.91,3.6344],[1948.865,3.4893],[1952.819,3.3504],[1956.773,3.2186],[1960.728,3.0949],[1964.682,2.9801],[1968.637,2.8753],[1972.591,2.7814],[1976.545,2.6994],[1980.5,2.6301],[1984.454,2.5746],[1988.409,2.5338],[1992.363,2.5086],[1996.317,2.5],[2004.889,2.4723],[2013.46,2.4009],[2022.032,2.3032],[2030.603,2.1968],[2039.174,2.0991],[2047.746,2.0277],[2056.317,2.0],[2066.139,2.0061],[2075.96,2.0243],[2085.782,2.054],[2095.603,2.0948],[2105.424,2.1462],[2115.246,2.2079],[2125.067,2.2793],[2134.889,2.3601],[2144.71,2.4497],[2154.532,2.5478],[2164.353,2.6539],[2174.174,2.7675],[2183.996,2.8882],[2193.817,3.0156],[2203.639,3.1492],[2213.46,3.2886],[2223.282,3.4333],[2233.103,3.583],[2242.924,3.737],[2252.746,3.895],[2262.567,4.0566],[2272.389,4.2213],[2282.21,4.3887],[2292.032,4.5583],[2301.853,4.7297],[2311.674,4.9024],[2321.496,5.076],[2341.139,5.424],[2350.96,5.5976],[2360.782,5.7703],[2370.603,5.9417],[2380.424,6.1113],[2390.246,6.2787],[2400.067,6.4434],[2409.889,6.605],[2419.71,6.763],[2429.532,6.917],[2439.353,7.0667],[2449.174,7.2114],[2458.996,7.3508],[2468.817,7.4844],[2478.639,7.6118],[2488.46,7.7325],[2498.282,7.8461],[2508.103,7.9522],[2517.924,8.0503],[2527.746,8.1399],[2537.567,8.2207],[2547.389,8.2921],[2557.21,8.3538],[2567.032,8.4052],[2576.853,8.446],[2586.674,8.4757],[2596.496,8.4939],[2606.317,8.5],[2615.841,8.4704],[2625.365,8.3853],[2634.889,8.2507],[2644.413,8.0724],[2653.936,7.8562],[2663.46,7.6079],[2672.984,7.3333],[2682.508,7.0384],[2692.032,6.7289],[2701.555,6.4106],[2711.079,6.0894],[2720.603,5.7711],[2730.127,5.4616],[2739.651,5.1667],[2749.174,4.8921],[2758.698,4.6438],[2768.222,4.4276],[2777.746,4.2493],[2787.27,4.1147],[2796.793,4.0296],[2806.317,4.0],[2810.07,3.9854],[2813.824,3.9446],[2817.577,3.8819],[2821.33,3.8017],[2825.083,3.7085],[2828.836,3.6064],[2836.342,3.3936],[2840.095,3.2915],[2843.848,3.1983],[2847.602,3.1181],[2851.355,3.0554],[2855.108,3.0146],[2858.861,3.0],[2865.225,2.9767],[2871.588,2.9128],[2877.952,2.8174],[2884.316,2.6995],[2890.679,2.568],[2897.043,2.432],[2903.406,2.3005],[2909.77,2.1826],[2916.134,2.0872],[2922.497,2.0233],[2928.861,2.0],[2932.788,1.9928],[2936.715,1.972],[2940.642,1.9393],[2944.569,1.896],[2948.496,1.8438],[2952.423,1.784],[2956.35,1.7183],[2960.277,1.648],[2964.204,1.5747],[2972.058,1.4252],[2975.985,1.352],[2979.912,1.2818],[2983.839,1.216],[2987.766,1.1562],[2991.693,1.104],[2995.62,1.0608],[2999.547,1.028],[3003.474,1.0072],[3007.401,1.0],[3011.037,0.9767],[3014.674,0.9128],[3018.31,0.8174],[3021.946,0.6995],[3025.583,0.568],[3029.219,0.432],[3032.855,0.3005],[3036.492,0.1826],[3040.128,0.0872],[3043.764,0.0233],[3047.401,0.0],[3051.153,-0.0135],[3054.906,-0.0516],[3058.658,-0.1107],[3062.411,-0.1875],[3066.163,-0.2783],[3069.916,-0.3797],[3073.668,-0.4881],[3081.173,-0.7119],[3084.925,-0.8203],[3088.678,-0.9217],[3092.43,-1.0125],[3096.183,-1.0893],[3099.935,-1.1484],[3103.688,-1.1865],[3107.44,-1.2],[3111.207,-1.2012],[3114.974,-1.2048],[3118.741,-1.2105],[3122.508,-1.2183],[3126.275,-1.2279],[3130.041,-1.2392],[3133.808,-1.252],[3137.575,-1.2662],[3141.342,-1.2816],[3145.109,-1.298],[3148.876,-1.3154],[3152.643,-1.3334],[3156.41,-1.352],[3160.177,-1.3711],[3163.944,-1.3903],[3167.71,-1.4097],[3171.477,-1.4289],[3175.244,-1.448],[3179.011,-1.4666],[3182.778,-1.4846],[3186.545,-1.502],[3190.312,-1.5184],[3194.079,-1.5338],[3197.846,-1.548],[3201.612,-1.5608],[3205.379,-1.5721],[3209.146,-1.5817],[3212.913,-1.5895],[3216.68,-1.5952],[3220.447,-1.5988],[3224.214,-1.6],[3228.001,-1.5945],[3231.788,-1.5787],[3235.575,-1.553],[3239.362,-1.5184],[3243.148,-1.4753],[3246.935,-1.4247],[3250.722,-1.367],[3254.509,-1.3031],[3258.296,-1.2337],[3262.083,-1.1593],[3265.87,-1.0808],[3269.657,-0.9988],[3273.444,-0.9141],[3277.231,-0.8272],[3281.018,-0.7389],[3288.592,-0.5611],[3292.379,-0.4728],[3296.166,-0.3859],[3299.952,-0.3012],[3303.739,-0.2192],[3307.526,-0.1407],[3311.313,-0.0663],[3315.1,0.0031],[3318.887,0.067],[3322.674,0.1247],[3326.461,0.1753],[3330.248,0.2184],[3334.035,0.253],[3337.822,0.2787],[3341.609,0.2945],[3345.396,0.3],[3349.041,0.3136],[3352.686,0.3525],[3356.332,0.4138],[3359.977,0.4943],[3363.622,0.5912],[3367.267,0.7015],[3370.913,0.8222],[3374.558,0.9504],[3378.203,1.083],[3381.849,1.217],[3385.494,1.3496],[3389.139,1.4778],[3392.785,1.5985],[3396.43,1.7088],[3400.075,1.8057],[3403.721,1.8862],[3407.366,1.9475],[3411.011,1.9864],[3414.656,2.0],[3418.577,1.9988],[3422.498,1.9953],[3426.419,1.9896],[3430.34,1.9819],[3434.261,1.9723],[3438.182,1.961],[3442.102,1.948],[3446.023,1.9336],[3449.944,1.9178],[3453.865,1.9009],[3457.786,1.8829],[3461.707,1.864],[3465.628,1.8443],[3469.548,1.824],[3473.469,1.8032],[3477.39,1.7821],[3481.311,1.7607],[3485.232,1.7393],[3489.153,1.7179],[3493.074,1.6968],[3496.994,1.676],[3500.915,1.6557],[3504.836,1.636],[3508.757,1.6171],[3512.678,1.5991],[3516.599,1.5822],[3520.52,1.5664],[3524.44,1.552],[3528.361,1.539],[3532.282,1.5277],[3536.203,1.5181],[3540.124,1.5104],[3544.045,1.5047],[3547.966,1.5012],[3551.886,1.5],[3555.722,1.488],[3559.557,1.4536],[3563.392,1.3996],[3567.227,1.3285],[3571.062,1.243],[3574.897,1.1457],[3578.732,1.0392],[3582.567,0.9262],[3586.402,0.8092],[3590.237,0.6908],[3594.072,0.5738],[3597.908,0.4608],[3601.743,0.3543],[3605.578,0.257],[3609.413,0.1715],[3613.248,0.1004],[3617.083,0.0464],[3620.918,0.012],[3624.753,0.0],[3823.043,0.0]]},
"road/wheel-1": {"copyright":"(C) 2001, 2012 by Eric Espi\u00e9, Bernhard Wymann","len":4328.538,"segs":[[460.0,0.0],[73.304,-0.0166667],[436.332,-0.001],[4.695,-0.0111111],[4.695,-0.0108108],[4.695,-0.0105263],[4.695,-0.0102564],[4.695,-0.01],[4.695,-0.0097561],[4.695,-0.00952381],[4.695,-0.00930233],[4.695,-0.00909091],[4.695,-0.00888889],[4.695,-0.00869565],[4.695,-0.00851064],[4.695,-0.00833333],[4.695,-0.00816327],[4.695,-0.008],[4.695,-0.00784314],[4.695,-0.00769231],[4.695,-0.00754717],[4.695,-0.00740741],[4.695,-0.00727273],[4.695,-0.00714286],[4.595,-0.00769231],[4.595,-0.00782241],[4.595,-0.00795699],[4.595,-0.00809628],[4.595,-0.00824053],[4.595,-0.00839002],[4.595,-0.00854503],[4.595,-0.00870588],[4.595,-0.0088729],[4.595,-0.00904645],[4.595,-0.00922693],[4.595,-0.00941476],[4.595,-0.00961039],[4.595,-0.00981432],[4.595,-0.0100271],[4.595,-0.0102493],[4.595,-0.0104816],[4.595,-0.0107246],[4.595,-0.0109792],[4.595,-0.0112462],[4.595,-0.0115265],[4.595,-0.0118211],[4.595,-0.0121311],[4.595,-0.0124579],[4.595,-0.0128028],[4.595,-0.0131673],[4.595,-0.0135531],[4.595,-0.0139623],[4.595,-0.0143969],[4.595,-0.0148594],[4.595,-0.0153527],[4.595,-0.0158798],[4.595,-0.0164444],[4.595,-0.0170507],[4.595,-0.0177033],[4.595,-0.018408],[4.595,-0.019171],[4.595,-0.02],[4.695,0.0166667],[4.695,0.015625],[4.695,0.0147059],[4.695,0.0138889],[4.695,0.0131579],[4.695,0.0125],[4.695,0.0119048],[4.695,0.0113636],[4.695,0.0108696],[4.695,0.0104167],[4.695,0.01],[4.695,0.00961538],[4.695,0.00925926],[4.695,0.00892857],[4.695,0.00862069],[9.233,0.00833333],[4.537,0.00785714],[4.537,0.00743243],[4.537,0.00705128],[4.537,0.00670732],[4.537,0.00639535],[4.537,0.00611111],[4.537,0.00585106],[4.537,0.00561224],[4.537,0.00539216],[4.537,0.00518868],[4.537,0.005],[4.503,0.00555556],[4.503,0.00573248],[4.503,0.00592105],[4.503,0.00612245],[4.503,0.00633803],[4.503,0.00656934],[4.503,0.00681818],[4.503,0.00708661],[4.503,0.00737705],[4.503,0.00769231],[4.503,0.00803571],[4.503,0.00841121],[4.503,0.00882353],[4.503,0.00927835],[4.503,0.00978261],[4.503,0.0103448],[4.503,0.0109756],[4.503,0.0116883],[4.503,0.0125],[30.0,0.0],[4.617,-0.0166667],[4.617,-0.0153846],[4.617,-0.0142857],[4.617,-0.0133333],[4.617,-0.0125],[4.617,-0.0117647],[4.617,-0.0111111],[4.617,-0.0105263],[4.617,-0.01],[4.617,-0.00952381],[4.617,-0.00909091],[4.617,-0.00869565],[4.617,-0.00833333],[4.749,-0.0166667],[4.749,-0.0157895],[4.749,-0.015],[4.749,-0.0142857],[4.749,-0.0136364],[4.749,-0.0130435],[4.749,-0.0125],[4.749,-0.012],[4.749,-0.0115385],[4.749,-0.0111111],[4.749,-0.0107143],[4.749,-0.0103448],[4.749,-0.01],[4.749,-0.00967742],[4.749,-0.009375],[4.749,-0.00909091],[4.749,-0.00882353],[4.749,-0.00857143],[4.749,-0.00833333],[4.617,0.0166667],[4.617,0.0153846],[4.617,0.0142857],[4.617,0.0133333],[4.617,0.0125],[4.617,0.0117647],[4.617,0.0111111],[4.617,0.0105263],[4.617,0.01],[4.617,0.00952381],[4.617,0.00909091],[4.617,0.00869565],[4.617,0.00833333],[4.534,0.00714286],[4.534,0.00691358],[4.534,0.00669856],[4.534,0.00649652],[4.534,0.00630631],[4.534,0.00612691],[4.534,0.00595745],[4.534,0.0057971],[4.534,0.00564516],[4.534,0.00550098],[4.534,0.00536398],[4.534,0.00523364],[4.534,0.00510949],[4.534,0.00499109],[4.534,0.00487805],[4.534,0.00477002],[4.534,0.00466667],[4.534,0.0045677],[4.534,0.00447284],[4.534,0.00438185],[4.534,0.00429448],[4.534,0.00421053],[4.534,0.00412979],[4.534,0.0040521],[4.534,0.00397727],[4.534,0.00390516],[4.534,0.00383562],[4.534,0.00376851],[4.534,0.0037037],[4.534,0.00364109],[4.534,0.00358056],[4.534,0.00352201],[4.534,0.00346535],[4.534,0.00341048],[4.534,0.00335731],[4.534,0.00330579],[4.534,0.00325581],[4.534,0.00320733],[4.534,0.00316027],[4.534,0.00311457],[4.534,0.00307018],[4.534,0.00302703],[4.534,0.00298507],[4.534,0.00294427],[4.534,0.00290456],[4.534,0.00286592],[4.534,0.00282828],[4.534,0.00279163],[4.534,0.00275591],[4.534,0.00272109],[4.534,0.00268714],[4.534,0.00265403],[4.534,0.00262172],[4.534,0.00259019],[4.534,0.00255941],[4.534,0.00252936],[4.534,0.0025],[31.416,-0.0166667],[280.0,0.0],[4.79,-0.005],[4.79,-0.00504065],[4.79,-0.00508197],[4.79,-0.00512397],[4.79,-0.00516667],[4.79,-0.00521008],[4.79,-0.00525424],[4.79,-0.00529915],[4.79,-0.00534483],[4.79,-0.0053913],[4.79,-0.0054386],[4.79,-0.00548673],[4.79,-0.00553571],[4.79,-0.00558559],[4.79,-0.00563636],[4.79,-0.00568807],[4.79,-0.00574074],[4.79,-0.00579439],[4.79,-0.00584906],[4.79,-0.00590476],[4.79,-0.00596154],[4.79,-0.00601942],[4.79,-0.00607843],[4.79,-0.00613861],[4.79,-0.0062],[4.79,-0.00626263],[4.79,-0.00632653],[4.79,-0.00639175],[4.79,-0.00645833],[4.79,-0.00652632],[4.79,-0.00659574],[4.79,-0.00666667],[4.79,-0.00673913],[4.79,-0.00681319],[4.79,-0.00688889],[4.79,-0.00696629],[4.79,-0.00704545],[4.79,-0.00712644],[4.79,-0.0072093],[4.79,-0.00729412],[4.79,-0.00738095],[4.79,-0.00746988],[4.79,-0.00756098],[4.79,-0.00765432],[4.79,-0.00775],[4.79,-0.0078481],[4.79,-0.00794872],[4.79,-0.00805195],[4.79,-0.00815789],[4.79,-0.00826667],[4.79,-0.00837838],[4.79,-0.00849315],[4.79,-0.00861111],[4.79,-0.00873239],[4.79,-0.00885714],[4.79,-0.00898551],[4.79,-0.00911765],[4.79,-0.00925373],[4.79,-0.00939394],[4.79,-0.00953846],[4.79,-0.0096875],[4.79,-0.00984127],[4.79,-0.01],[420.0,0.0],[4.862,-0.02],[4.862,-0.0192308],[4.862,-0.0185185],[4.862,-0.0178571],[4.862,-0.0172414],[4.862,-0.0166667],[4.862,-0.016129],[4.862,-0.015625],[4.862,-0.0151515],[4.862,-0.0147059],[4.862,-0.0142857],[4.862,-0.0138889],[4.862,-0.0135135],[4.862,-0.0131579],[4.862,-0.0128205],[4.862,-0.0125],[40.0,0.0],[2.588,-0.0142857],[2.588,-0.0146226],[2.588,-0.0149758],[2.588,-0.0153465],[2.588,-0.015736],[2.588,-0.0161458],[2.588,-0.0165775],[2.588,-0.017033],[2.588,-0.0175141],[2.588,-0.0180233],[2.588,-0.0185629],[2.588,-0.0191358],[2.588,-0.0197452],[2.588,-0.0203947],[2.588,-0.0210884],[2.588,-0.021831],[2.588,-0.0226277],[2.588,-0.0234848],[2.588,-0.0244094],[2.588,-0.0254098],[2.588,-0.0264957],[2.588,-0.0276786],[2.588,-0.028972],[2.588,-0.0303922],[2.588,-0.0319588],[2.588,-0.0336957],[2.588,-0.0356322],[2.588,-0.0378049],[2.588,-0.0402597],[2.588,-0.0430556],[2.588,-0.0462687],[2.588,-0.05],[309.596,0.0],[4.831,0.0166667],[4.831,0.0161972],[4.831,0.0157534],[4.831,0.0153333],[4.831,0.0149351],[4.831,0.014557],[4.831,0.0141975],[4.831,0.0138554],[4.831,0.0135294],[4.831,0.0132184],[4.831,0.0129213],[4.831,0.0126374],[4.831,0.0123656],[4.831,0.0121053],[4.831,0.0118557],[4.831,0.0116162],[4.831,0.0113861],[4.831,0.011165],[4.831,0.0109524],[4.831,0.0107477],[4.831,0.0105505],[4.831,0.0103604],[4.831,0.010177],[4.831,0.01],[4.76,0.01],[7.329,0.00833333],[2.569,0.00842767],[2.569,0.00852417],[2.569,0.00862291],[2.569,0.00872396],[2.569,0.0088274],[2.569,0.00893333],[2.569,0.00904184],[2.569,0.00915301],[2.569,0.00926694],[2.569,0.00938375],[2.569,0.00950355],[2.569,0.00962644],[2.569,0.00975255],[2.569,0.00988201],[2.569,0.0100149],[2.569,0.0101515],[2.569,0.0102919],[2.569,0.0104361],[2.569,0.0105845],[2.569,0.0107372],[2.569,0.0108943],[2.569,0.0110561],[2.569,0.0112228],[2.569,0.0113946],[2.569,0.0115717],[2.569,0.0117544],[2.569,0.011943],[2.569,0.0121377],[2.569,0.0123389],[2.569,0.0125468],[2.569,0.0127619],[2.569,0.0129845],[2.569,0.013215],[2.569,0.0134538],[2.569,0.0137014],[2.569,0.0139583],[2.569,0.0142251],[2.569,0.0145022],[2.569,0.0147903],[2.569,0.0150901],[2.569,0.0154023],[2.569,0.0157277],[2.569,0.0160671],[2.569,0.0164216],[2.569,0.016792],[2.569,0.0171795],[2.569,0.0175853],[2.569,0.0180108],[2.569,0.0184573],[2.569,0.0189266],[2.569,0.0194203],[2.569,0.0199405],[2.569,0.0204893],[2.569,0.0210692],[2.569,0.0216828],[2.569,0.0223333],[2.569,0.0230241],[2.569,0.0237589],[2.569,0.0245421],[2.569,0.0253788],[2.569,0.0262745],[2.569,0.0272358],[2.569,0.02827],[2.569,0.029386],[2.569,0.0305936],[2.569,0.0319048],[2.569,0.0333333],[117.81,-0.00666667],[83.776,-0.00833333],[47.124,-0.0333333],[20.0,0.0],[45.378,0.025],[214.227,0.0]],"turn":-6.28319,"width":14.0,"z":[[0.0,0.0],[1.0,0.0],[8.143,-0.0055],[15.286,-0.0198],[22.429,-0.0394],[29.571,-0.0606],[36.714,-0.0802],[43.857,-0.0945],[51.0,-0.1],[55.167,-0.0926],[59.333,-0.0741],[67.667,-0.0259],[71.833,-0.0074],[76.0,0.0],[80.167,-0.0074],[84.333,-0.0259],[92.667,-0.0741],[96.833,-0.0926],[101.0,-0.1],[108.0,-0.0946],[115.0,-0.0806],[122.0,-0.0614],[129.0,-0.0406],[136.0,-0.0214],[143.0,-0.0074],[150.0,-0.002],[151.0,-0.002],[158.25,-0.0201],[172.75,-0.0999],[180.0,-0.118],[187.143,-0.1069],[194.286,-0.0783],[201.429,-0.0393],[208.571,0.0033],[215.714,0.0423],[222.857,0.0709],[230.0,0.082],[237.143,0.0654],[244.286,0.0225],[251.429,-0.0361],[258.571,-0.0999],[265.714,-0.1585],[272.857,-0.2014],[280.0,-0.218],[287.143,-0.2014],[294.286,-0.1585],[301.429,-0.0999],[308.571,-0.0361],[315.714,0.0225],[322.857,0.0654],[330.0,0.082],[337.143,0.0709],[344.286,0.0423],[351.429,0.0033],[358.571,-0.0393],[365.714,-0.0783],[372.857,-0.1069],[380.0,-0.118],[460.0,-0.118],[464.887,-0.1306],[469.774,-0.1667],[474.661,-0.2236],[479.548,-0.2987],[484.435,-0.3895],[489.322,-0.4933],[494.208,-0.6076],[499.095,-0.7296],[503.982,-0.8569],[513.756,-1.1167],[518.643,-1.2439],[523.53,-1.366],[528.417,-1.4803],[533.304,-1.5841],[538.064,-1.6751],[542.824,-1.7587],[547.584,-1.836],[552.344,-1.9082],[557.104,-1.9765],[561.864,-2.042],[566.624,-2.1059],[571.384,-2.1694],[576.144,-2.2338],[580.904,-2.3],[585.664,-2.3695],[590.512,-2.4382],[595.36,-2.4994],[600.208,-2.5533],[605.056,-2.6005],[609.904,-2.6414],[614.753,-2.6765],[619.601,-2.7062],[624.449,-2.731],[629.297,-2.7513],[634.145,-2.7675],[638.993,-2.7801],[643.841,-2.7896],[648.689,-2.7965],[653.538,-2.801],[658.386,-2.8038],[663.234,-2.8052],[668.082,-2.8057],[672.93,-2.8058],[680.41,-2.7913],[687.89,-2.7539],[695.37,-2.7028],[702.85,-2.647],[710.33,-2.5959],[717.81,-2.5585],[725.29,-2.544],[733.047,-2.5785],[740.804,-2.6716],[748.561,-2.8077],[756.318,-2.9715],[764.075,-3.1473],[771.832,-3.3197],[779.589,-3.4731],[787.346,-3.5921],[795.103,-3.661],[803.037,-3.7042],[810.97,-3.7541],[818.903,-3.8103],[826.836,-3.8721],[834.77,-3.9393],[842.703,-4.0111],[850.636,-4.0873],[858.57,-4.1672],[866.503,-4.2504],[874.436,-4.3363],[882.37,-4.4246],[890.303,-4.5147],[898.236,-4.606],[906.17,-4.6983],[914.103,-4.7908],[922.036,-4.8831],[929.97,-4.9749],[937.903,-5.0654],[945.836,-5.1543],[953.77,-5.2411],[961.703,-5.3253],[969.636,-5.4063],[1068.229,-6.4099],[1072.824,-6.4724],[1077.418,-6.56],[1082.013,-6.6716],[1086.608,-6.8062],[1091.202,-6.9628],[1095.797,-7.1404],[1100.392,-7.3379],[1104.986,-7.5542],[1109.581,-7.7885],[1114.176,-8.0396],[1118.77,-8.3064],[1123.365,-8.5881],[1127.96,-8.8835],[1132.554,-9.1916],[1137.149,-9.5114],[1141.744,-9.8418],[1146.338,-10.1818],[1150.933,-10.5305],[1155.528,-10.8867],[1160.122,-11.2494],[1164.717,-11.6176],[1169.312,-11.9903],[1173.906,-12.3664],[1178.501,-12.7449],[1183.096,-13.1248],[1187.69,-13.5051],[1192.285,-13.8846],[1196.88,-14.2625],[1201.474,-14.6376],[1206.069,-15.0089],[1210.664,-15.3754],[1215.258,-15.736],[1219.853,-16.0898],[1224.448,-16.4357],[1229.042,-16.7727],[1233.637,-17.0997],[1238.232,-17.4157],[1242.826,-17.7196],[1317.952,-22.432],[1322.49,-22.6964],[1327.027,-22.9337],[1331.564,-23.1476],[1336.102,-23.3422],[1340.639,-23.5212],[1345.176,-23.6887],[1349.714,-23.8483],[1358.788,-24.1599],[1363.326,-24.3196],[1367.863,-24.487],[1372.4,-24.6661],[1376.903,-24.8473],[1381.405,-25.0101],[1385.908,-25.1559],[1390.41,-25.2864],[1394.913,-25.4031],[1399.415,-25.5076],[1403.918,-25.6015],[1408.42,-25.6865],[1412.923,-25.764],[1417.426,-25.8357],[1421.928,-25.9032],[1426.431,-25.9681],[1430.933,-26.0318],[1435.436,-26.0962],[1439.938,-26.1626],[1444.441,-26.2327],[1448.943,-26.3081],[1453.446,-26.3904],[1457.948,-26.4812],[1487.948,-27.0812],[1492.565,-27.1636],[1497.182,-27.2196],[1501.799,-27.2528],[1506.415,-27.2665],[1511.032,-27.2642],[1515.649,-27.2494],[1520.266,-27.2253],[1524.883,-27.1956],[1529.499,-27.1636],[1534.116,-27.1327],[1538.733,-27.1064],[1543.35,-27.0881],[1547.966,-27.0812],[1638.2,-27.0812],[1642.817,-27.0669],[1647.434,-27.0263],[1652.051,-26.9628],[1656.667,-26.8799],[1661.284,-26.7809],[1665.901,-26.6694],[1670.518,-26.5487],[1675.135,-26.4223],[1679.751,-26.2936],[1684.368,-26.166],[1688.985,-26.0431],[1693.602,-25.9281],[1698.218,-25.8246],[1956.669,-20.1697],[1988.085,-19.5414],[1992.252,-19.465],[1996.418,-19.4025],[2000.585,-19.3539],[2004.752,-19.3192],[2008.918,-19.2983],[2013.085,-19.2914],[2020.228,-19.3052],[2027.371,-19.3409],[2034.514,-19.3898],[2041.656,-19.443],[2048.799,-19.4918],[2055.942,-19.5275],[2063.085,-19.5414],[2067.252,-19.5286],[2071.418,-19.4951],[2075.585,-19.4476],[2083.918,-19.3388],[2088.085,-19.2914],[2095.585,-19.1566],[2103.085,-18.9258],[2110.585,-18.634],[2118.085,-18.3164],[2125.585,-18.0082],[2133.085,-17.7445],[2140.585,-17.5605],[2148.085,-17.4914],[2152.822,-17.4746],[2157.559,-17.4268],[2162.295,-17.352],[2167.032,-17.2541],[2171.769,-17.1371],[2176.506,-17.0048],[2181.243,-16.8613],[2185.98,-16.7104],[2190.717,-16.5561],[2195.453,-16.4023],[2200.19,-16.253],[2204.927,-16.112],[2209.664,-15.9835],[2214.401,-15.8711],[2219.138,-15.779],[2223.874,-15.7111],[2228.611,-15.6712],[2233.348,-15.6633],[2238.085,-15.6914],[2268.085,-15.9914],[2272.875,-16.042],[2277.665,-16.0942],[2282.454,-16.1478],[2287.244,-16.2027],[2292.034,-16.2589],[2296.824,-16.3164],[2301.614,-16.3749],[2306.403,-16.4345],[2311.193,-16.4951],[2315.983,-16.5566],[2320.773,-16.619],[2325.563,-16.682],[2330.352,-16.7458],[2335.142,-16.8102],[2339.932,-16.8751],[2344.722,-16.9404],[2349.512,-17.0061],[2354.301,-17.0722],[2359.091,-17.1384],[2363.881,-17.2048],[2373.461,-17.3378],[2378.25,-17.4042],[2383.04,-17.4704],[2387.83,-17.5364],[2392.62,-17.6022],[2397.41,-17.6675],[2402.199,-17.7324],[2406.989,-17.7968],[2411.779,-17.8605],[2416.569,-17.9236],[2421.359,-17.9859],[2426.148,-18.0474],[2430.938,-18.108],[2435.728,-18.1677],[2440.518,-18.2262],[2445.308,-18.2836],[2450.097,-18.3399],[2454.887,-18.3948],[2459.677,-18.4484],[2464.467,-18.5005],[2469.257,-18.5512],[2474.046,-18.6003],[2478.836,-18.6477],[2483.626,-18.6933],[2488.416,-18.7372],[2493.206,-18.7792],[2497.995,-18.8192],[2502.785,-18.8572],[2507.575,-18.893],[2512.365,-18.9267],[2517.155,-18.9581],[2521.944,-18.9872],[2526.734,-19.0139],[2531.524,-19.0381],[2536.314,-19.0597],[2541.104,-19.0787],[2545.893,-19.095],[2550.683,-19.1084],[2555.473,-19.1191],[2560.263,-19.1267],[2565.053,-19.1314],[2569.842,-19.133],[2577.342,-19.1195],[2584.842,-19.0814],[2592.342,-19.0222],[2599.842,-18.9455],[2607.342,-18.8546],[2614.842,-18.7533],[2622.342,-18.6449],[2637.342,-18.4211],[2644.842,-18.3127],[2652.342,-18.2113],[2659.842,-18.1205],[2667.342,-18.0437],[2674.842,-17.9845],[2682.342,-17.9464],[2689.842,-17.933],[2697.535,-17.9498],[2705.227,-17.9967],[2712.919,-18.0682],[2720.612,-18.1587],[2728.304,-18.263],[2735.996,-18.3754],[2743.689,-18.4905],[2751.381,-18.603],[2759.073,-18.7072],[2766.766,-18.7978],[2774.458,-18.8692],[2782.15,-18.9161],[2789.842,-18.933],[2797.535,-18.9161],[2805.227,-18.8692],[2812.919,-18.7978],[2820.612,-18.7072],[2828.304,-18.603],[2835.996,-18.4905],[2843.689,-18.3754],[2851.381,-18.263],[2859.073,-18.1587],[2866.766,-18.0682],[2874.458,-17.9967],[2882.15,-17.9498],[2889.842,-17.933],[2897.535,-17.9498],[2905.227,-17.9967],[2912.919,-18.0682],[2920.612,-18.1587],[2928.304,-18.263],[2935.996,-18.3754],[2943.689,-18.4905],[2951.381,-18.603],[2959.073,-18.7072],[2966.766,-18.7978],[2974.458,-18.8692],[2982.15,-18.9161],[2989.842,-18.933],[2994.704,-18.951],[2999.566,-19.0028],[3004.428,-19.0848],[3009.29,-19.1935],[3014.151,-19.3256],[3019.013,-19.4774],[3023.875,-19.6455],[3028.737,-19.8264],[3033.599,-20.0166],[3038.46,-20.2126],[3043.322,-20.4109],[3048.184,-20.6081],[3053.046,-20.8006],[3057.907,-20.985],[3062.769,-21.1577],[3067.631,-21.3153],[3107.631,-22.5153],[3110.219,-22.6019],[3112.808,-22.6849],[3115.396,-22.7646],[3117.984,-22.8412],[3120.573,-22.9147],[3123.161,-22.9854],[3125.749,-23.0535],[3128.338,-23.1191],[3130.926,-23.1824],[3133.514,-23.2436],[3136.103,-23.3028],[3138.691,-23.3603],[3141.28,-23.4161],[3143.868,-23.4705],[3146.456,-23.5236],[3149.045,-23.5756],[3151.633,-23.6267],[3154.221,-23.6771],[3156.81,-23.7269],[3159.398,-23.7763],[3161.986,-23.8254],[3164.575,-23.8745],[3167.163,-23.9237],[3169.751,-23.9732],[3172.34,-24.0232],[3174.928,-24.0738],[3177.516,-24.1252],[3180.105,-24.1776],[3182.693,-24.2311],[3185.281,-24.2859],[3187.87,-24.3423],[3190.458,-24.4003],[3198.414,-24.5516],[3206.37,-24.6875],[3214.325,-24.8087],[3222.281,-24.9158],[3230.237,-25.0094],[3238.193,-25.0901],[3246.148,-25.1584],[3254.104,-25.215],[3262.06,-25.2604],[3270.016,-25.2953],[3277.972,-25.3203],[3285.927,-25.3359],[3293.883,-25.3428],[3301.839,-25.3415],[3309.795,-25.3326],[3317.75,-25.3168],[3325.706,-25.2946],[3333.662,-25.2667],[3341.618,-25.2336],[3349.573,-25.1959],[3353.82,-25.1623],[3358.067,-25.1109],[3362.314,-25.0525],[3366.561,-24.9977],[3370.808,-24.957],[3375.054,-24.9411],[3379.221,-24.9567],[3383.388,-24.9966],[3387.554,-25.0504],[3391.721,-25.1077],[3395.888,-25.1581],[3400.054,-25.1911],[3500.054,-25.6911],[3504.885,-25.6997],[3509.716,-25.6777],[3514.547,-25.6273],[3519.379,-25.551],[3524.21,-25.4509],[3529.041,-25.3295],[3533.872,-25.189],[3538.703,-25.0317],[3543.534,-24.8601],[3548.365,-24.6763],[3553.196,-24.4827],[3558.027,-24.2817],[3562.858,-24.0755],[3567.689,-23.8665],[3572.52,-23.657],[3577.351,-23.4493],[3582.182,-23.2457],[3587.013,-23.0485],[3591.844,-22.8601],[3596.675,-22.6828],[3601.506,-22.5189],[3606.337,-22.3706],[3611.168,-22.2404],[3615.999,-22.1306],[3620.759,-21.9986],[3625.519,-21.8426],[3628.088,-21.7522],[3630.657,-21.6601],[3633.227,-21.5664],[3635.796,-21.4709],[3638.365,-21.3739],[3640.934,-21.2753],[3643.503,-21.1752],[3646.072,-21.0737],[3648.642,-20.9706],[3651.211,-20.8662],[3653.78,-20.7604],[3656.349,-20.6532],[3658.918,-20.5448],[3661.487,-20.4351],[3664.057,-20.3243],[3666.626,-20.2122],[3669.195,-20.099],[3671.764,-19.9847],[3674.333,-19.8693],[3676.902,-19.753],[3679.472,-19.6356],[3682.041,-19.5173],[3684.61,-19.3981],[3687.179,-19.278],[3689.748,-19.1571],[3692.318,-19.0355],[3694.887,-18.913],[3697.456,-18.7899],[3700.025,-18.6661],[3702.594,-18.5417],[3705.163,-18.4166],[3707.733,-18.291],[3710.302,-18.1649],[3712.871,-18.0383],[3715.44,-17.9113],[3718.009,-17.7839],[3720.578,-17.6561],[3723.148,-17.528],[3725.717,-17.3996],[3728.286,-17.271],[3730.855,-17.1421],[3733.424,-17.0131],[3735.993,-16.884],[3738.563,-16.7548],[3741.132,-16.6255],[3743.701,-16.4962],[3746.27,-16.3669],[3748.839,-16.2377],[3751.409,-16.1086],[3753.978,-15.9797],[3756.547,-15.8509],[3759.116,-15.7223],[3761.685,-15.594],[3764.254,-15.466],[3766.824,-15.3384],[3769.393,-15.2111],[3771.962,-15.0842],[3774.531,-14.9578],[3777.1,-14.8318],[3779.669,-14.7064],[3782.239,-14.5816],[3784.808,-14.4573],[3787.377,-14.3337],[3789.946,-14.2108],[3792.515,-14.0887],[3795.084,-13.9672],[3797.654,-13.8466],[3800.223,-13.7268],[3805.132,-13.5275],[3810.04,-13.3225],[3814.949,-13.1125],[3819.858,-12.8978],[3824.766,-12.679],[3829.675,-12.4567],[3834.584,-12.2313],[3839.493,-12.0033],[3844.401,-11.7733],[3849.31,-11.5418],[3854.219,-11.3092],[3864.036,-10.843],[3868.945,-10.6105],[3873.854,-10.3789],[3878.763,-10.1489],[3883.671,-9.9209],[3888.58,-9.6955],[3893.489,-9.4732],[3898.398,-9.2544],[3903.306,-9.0398],[3908.215,-8.8297],[3913.124,-8.6247],[3918.033,-8.4254],[3922.961,-8.2297],[3927.889,-8.037],[3932.816,-7.8471],[3937.744,-7.6601],[3942.672,-7.476],[3947.6,-7.2949],[3952.528,-7.1166],[3957.456,-6.9412],[3962.384,-6.7687],[3967.312,-6.5991],[3972.24,-6.4325],[3977.168,-6.2687],[3982.096,-6.1078],[3987.024,-5.9498],[3991.952,-5.7947],[3996.88,-5.6425],[4001.808,-5.4932],[4004.754,-5.3996],[4007.699,-5.2963],[4010.644,-5.1847],[4013.589,-5.0662],[4016.535,-4.9422],[4019.48,-4.814],[4022.425,-4.6831],[4028.316,-4.4185],[4031.261,-4.2875],[4034.206,-4.1594],[4037.151,-4.0353],[4040.096,-3.9168],[4043.042,-3.8053],[4045.987,-3.7019],[4048.932,-3.6083],[4055.599,-3.3564],[4062.266,-3.0601],[4068.932,-2.8083],[4071.768,-2.7181],[4074.605,-2.6186],[4077.441,-2.5112],[4080.277,-2.397],[4083.113,-2.2776],[4085.949,-2.1542],[4088.785,-2.0281],[4094.457,-1.7733],[4097.294,-1.6472],[4100.13,-1.5238],[4102.966,-1.4044],[4105.802,-1.2903],[4108.638,-1.1828],[4111.474,-1.0833],[4114.31,-0.9932],[4122.214,-0.769],[4130.117,-0.5712],[4138.021,-0.4011],[4145.924,-0.2595],[4153.827,-0.1475],[4161.731,-0.0663],[4169.634,-0.0167],[4177.538,0.0],[4178.538,0.0],[4182.704,-0.0185],[4186.871,-0.0648],[4195.204,-0.1852],[4199.371,-0.2315],[4203.538,-0.25],[4207.704,-0.2315],[4211.871,-0.1852],[4220.204,-0.0648],[4224.371,-0.0185],[4228.538,0.0],[4328.538,0.0]]},
"road/wheel-2": {"copyright":"(C) 2005 by Charalampos Alexopoulos","len":6205.463,"segs":[[330.0,0.0],[3.868,-0.00625],[3.868,-0.00635838],[3.868,-0.00647059],[3.868,-0.00658683],[3.868,-0.00670732],[3.868,-0.0068323],[3.868,-0.00696203],[3.868,-0.00709677],[3.868,-0.00723684],[3.868,-0.00738255],[3.868,-0.00753425],[3.868,-0.00769231],[3.868,-0.00785714],[3.868,-0.0080292],[3.868,-0.00820896],[3.868,-0.00839695],[3.868,-0.00859375],[3.868,-0.0088],[3.868,-0.00901639],[3.868,-0.0092437],[3.868,-0.00948276],[3.868,-0.00973451],[3.868,-0.01],[3.829,-0.00714286],[3.829,-0.00723982],[3.829,-0.00733945],[3.829,-0.00744186],[3.829,-0.00754717],[3.829,-0.0076555],[3.829,-0.00776699],[3.829,-0.00788177],[3.829,-0.008],[3.829,-0.00812183],[3.829,-0.00824742],[3.829,-0.00837696],[3.829,-0.00851064],[3.829,-0.00864865],[3.829,-0.00879121],[3.829,-0.00893855],[3.829,-0.00909091],[35.0,0.0],[3.792,-0.025],[3.792,-0.0242424],[3.792,-0.0235294],[3.792,-0.0228571],[3.792,-0.0222222],[3.792,-0.0216216],[3.792,-0.0210526],[3.792,-0.0205128],[3.792,-0.02],[3.792,-0.0195122],[3.792,-0.0190476],[3.792,-0.0186047],[3.792,-0.0181818],[3.792,-0.0177778],[3.792,-0.0173913],[3.792,-0.0170213],[3.792,-0.0166667],[3.865,-0.01],[3.865,-0.0100719],[3.865,-0.0101449],[3.865,-0.010219],[3.865,-0.0102941],[3.865,-0.0103704],[3.865,-0.0104478],[3.865,-0.0105263],[3.865,-0.0106061],[3.865,-0.010687],[3.865,-0.0107692],[3.865,-0.0108527],[3.865,-0.0109375],[3.865,-0.0110236],[3.865,-0.0111111],[3.792,-0.00333333],[3.792,-0.00340426],[3.792,-0.00347826],[3.792,-0.00355556],[3.792,-0.00363636],[3.792,-0.00372093],[3.792,-0.00380952],[3.792,-0.00390244],[3.792,-0.004],[3.792,-0.00410256],[3.792,-0.00421053],[3.792,-0.00432432],[3.792,-0.00444444],[3.792,-0.00457143],[3.792,-0.00470588],[3.792,-0.00484848],[3.792,-0.005],[3.857,0.00222222],[3.857,0.00224138],[3.857,0.00226087],[3.857,0.0022807],[3.857,0.00230088],[3.857,0.00232143],[3.857,0.00234234],[3.857,0.00236364],[3.857,0.00238532],[3.857,0.00240741],[3.857,0.00242991],[3.857,0.00245283],[3.857,0.00247619],[3.857,0.0025],[3.857,0.00252427],[3.857,0.00254902],[3.857,0.00257426],[3.857,0.0026],[3.857,0.00262626],[3.857,0.00265306],[3.857,0.00268041],[3.857,0.00270833],[3.857,0.00273684],[3.857,0.00276596],[3.857,0.0027957],[3.857,0.00282609],[3.857,0.00285714],[3.833,0.00769231],[3.833,0.00786517],[3.833,0.00804598],[3.833,0.00823529],[3.833,0.00843373],[3.833,0.00864198],[3.833,0.00886076],[3.833,0.00909091],[3.833,0.00933333],[3.833,0.00958904],[3.833,0.00985915],[3.833,0.0101449],[3.833,0.0104478],[3.833,0.0107692],[3.833,0.0111111],[3.833,0.0114754],[3.833,0.0118644],[3.833,0.0122807],[3.833,0.0127273],[3.833,0.0132075],[3.833,0.0137255],[3.833,0.0142857],[2.936,-0.00526316],[2.936,-0.00546708],[2.936,-0.00568744],[2.936,-0.00592631],[2.936,-0.00618612],[2.936,-0.00646976],[2.936,-0.00678066],[2.936,-0.00712295],[2.936,-0.00750163],[2.936,-0.00792284],[2.936,-0.00839416],[2.936,-0.00892511],[2.936,-0.00952775],[2.936,-0.0102177],[2.936,-0.0110153],[2.936,-0.0119481],[2.936,-0.0130533],[2.936,-0.014384],[2.936,-0.0160167],[2.936,-0.0180676],[2.936,-0.0207207],[2.936,-0.0242872],[2.936,-0.0293367],[2.936,-0.037037],[21.0,0.0],[3.696,-0.02],[3.696,-0.0186047],[3.696,-0.0173913],[3.696,-0.0163265],[3.696,-0.0153846],[3.696,-0.0145455],[3.696,-0.0137931],[3.696,-0.0131148],[3.696,-0.0125],[30.0,0.0],[3.962,0.00952381],[3.962,0.00957096],[3.962,0.00961857],[3.962,0.00966667],[3.962,0.00971524],[3.962,0.00976431],[3.962,0.00981387],[3.962,0.00986395],[3.962,0.00991453],[3.962,0.00996564],[3.962,0.0100173],[3.962,0.0100694],[3.962,0.0101222],[3.962,0.0101754],[3.962,0.0102293],[3.962,0.0102837],[3.962,0.0103387],[3.962,0.0103943],[3.962,0.0104505],[3.962,0.0105072],[3.962,0.0105647],[3.962,0.0106227],[3.962,0.0106814],[3.962,0.0107407],[3.962,0.0108007],[3.962,0.0108614],[3.962,0.0109228],[3.962,0.0109848],[3.962,0.0110476],[3.962,0.0111111],[3.736,0.00222222],[3.736,0.00226415],[3.736,0.00230769],[3.736,0.00235294],[3.736,0.0024],[3.736,0.00244898],[3.736,0.0025],[3.736,0.00255319],[3.736,0.0026087],[3.736,0.00266667],[3.736,0.00272727],[3.736,0.0027907],[3.736,0.00285714],[3.071,-0.00434783],[3.071,-0.00448],[3.071,-0.00462046],[3.071,-0.00477002],[3.071,-0.00492958],[3.071,-0.00510018],[3.071,-0.00528302],[3.071,-0.00547945],[3.071,-0.00569106],[3.071,-0.00591966],[3.071,-0.0061674],[3.071,-0.00643678],[3.071,-0.00673077],[3.071,-0.0070529],[3.071,-0.00740741],[3.071,-0.00779944],[3.071,-0.00823529],[3.071,-0.00872274],[3.071,-0.00927152],[3.071,-0.00989399],[3.071,-0.0106061],[3.071,-0.0114286],[3.071,-0.0123894],[3.071,-0.0135266],[3.071,-0.0148936],[3.071,-0.016568],[3.071,-0.0186667],[3.071,-0.021374],[3.071,-0.025],[3.761,-0.01],[3.761,-0.0102703],[3.761,-0.0105556],[3.761,-0.0108571],[3.761,-0.0111765],[3.761,-0.0115152],[3.761,-0.011875],[3.761,-0.0122581],[3.761,-0.0126667],[3.761,-0.0131034],[3.761,-0.0135714],[3.761,-0.0140741],[3.761,-0.0146154],[3.761,-0.0152],[3.761,-0.0158333],[3.761,-0.0165217],[3.761,-0.0172727],[3.761,-0.0180952],[3.761,-0.019],[3.761,-0.02],[50.0,0.0],[3.976,0.00769231],[3.976,0.00771028],[3.976,0.00772834],[3.976,0.00774648],[3.976,0.00776471],[3.976,0.00778302],[3.976,0.00780142],[3.976,0.00781991],[3.976,0.00783848],[3.976,0.00785714],[3.976,0.00787589],[3.976,0.00789474],[3.976,0.00791367],[3.976,0.00793269],[3.976,0.00795181],[3.976,0.00797101],[3.976,0.00799031],[3.976,0.00800971],[3.976,0.0080292],[3.976,0.00804878],[3.976,0.00806846],[3.976,0.00808824],[3.976,0.00810811],[3.976,0.00812808],[3.976,0.00814815],[3.976,0.00816832],[3.976,0.00818859],[3.976,0.00820896],[3.976,0.00822943],[3.976,0.00825],[3.976,0.00827068],[3.976,0.00829146],[3.976,0.00831234],[3.976,0.00833333],[3.928,0.00625],[3.928,0.00621218],[3.928,0.00617482],[3.928,0.0061379],[3.928,0.00610143],[3.928,0.00606538],[3.928,0.00602976],[3.928,0.00599455],[3.928,0.00595975],[3.928,0.00592536],[3.928,0.00589135],[3.928,0.00585774],[3.928,0.00582451],[3.928,0.00579165],[3.928,0.00575916],[3.928,0.00572704],[3.928,0.00569527],[3.928,0.00566385],[3.928,0.00563277],[3.928,0.00560204],[3.928,0.00557164],[3.928,0.00554156],[3.928,0.00551181],[3.928,0.00548238],[3.928,0.00545326],[3.928,0.00542445],[3.928,0.00539594],[3.928,0.00536772],[3.928,0.00533981],[3.928,0.00531218],[3.928,0.00528483],[3.928,0.00525777],[3.928,0.00523098],[3.928,0.00520446],[3.928,0.00517821],[3.928,0.00515222],[3.928,0.0051265],[3.928,0.00510103],[3.928,0.00507581],[3.928,0.00505084],[3.928,0.00502611],[3.928,0.00500162],[3.928,0.00497738],[3.928,0.00495336],[3.928,0.00492958],[3.928,0.00490602],[3.928,0.00488269],[3.928,0.00485958],[3.928,0.00483668],[3.928,0.004814],[3.928,0.00479154],[3.928,0.00476928],[3.928,0.00474723],[3.928,0.00472538],[3.928,0.00470373],[3.928,0.00468227],[3.928,0.00466102],[3.928,0.00463995],[3.928,0.00461908],[3.928,0.00459839],[3.928,0.00457788],[3.928,0.00455756],[3.928,0.00453742],[3.928,0.00451745],[3.928,0.00449766],[3.928,0.00447805],[3.928,0.0044586],[3.928,0.00443932],[3.928,0.00442021],[3.928,0.00440126],[3.928,0.00438247],[3.928,0.00436384],[3.928,0.00434537],[3.928,0.00432706],[3.928,0.0043089],[3.928,0.00429089],[3.928,0.00427303],[3.928,0.00425532],[73.304,0.00285714],[130.0,0.0],[2.956,-0.00625],[2.956,-0.00655738],[2.956,-0.00689655],[2.956,-0.00727273],[2.956,-0.00769231],[2.956,-0.00816327],[2.956,-0.00869565],[2.956,-0.00930233],[2.956,-0.01],[2.956,-0.0108108],[2.956,-0.0117647],[2.956,-0.0129032],[2.956,-0.0142857],[2.956,-0.016],[2.956,-0.0181818],[2.956,-0.0210526],[2.956,-0.025],[2.956,-0.0307692],[2.956,-0.04],[120.0,0.0],[3.784,-0.04],[3.784,-0.0389105],[3.784,-0.0378788],[3.784,-0.0369004],[3.784,-0.0359712],[3.784,-0.0350877],[3.784,-0.0342466],[3.784,-0.0334448],[3.784,-0.0326797],[3.784,-0.0319489],[3.784,-0.03125],[300.0,0.0],[3.843,-0.00869565],[3.843,-0.00864865],[3.843,-0.00860215],[3.843,-0.00855615],[3.843,-0.00851064],[3.843,-0.00846561],[3.843,-0.00842105],[3.843,-0.00837696],[3.843,-0.00833333],[3.843,-0.00829016],[3.843,-0.00824742],[3.843,-0.00820513],[3.843,-0.00816327],[3.843,-0.00812183],[3.843,-0.00808081],[3.843,-0.0080402],[3.843,-0.008],[3.843,-0.0079602],[3.843,-0.00792079],[3.843,-0.00788177],[3.843,-0.00784314],[3.843,-0.00780488],[3.843,-0.00776699],[3.843,-0.00772947],[3.843,-0.00769231],[3.563,0.00454545],[3.563,0.00472441],[3.563,0.00491803],[3.563,0.00512821],[3.563,0.00535714],[3.563,0.00560748],[3.563,0.00588235],[3.563,0.00618557],[3.563,0.00652174],[3.563,0.00689655],[3.563,0.00731707],[3.563,0.00779221],[3.563,0.00833333],[3.563,0.00895522],[3.563,0.00967742],[3.563,0.0105263],[3.563,0.0115385],[3.563,0.012766],[3.563,0.0142857],[3.805,0.0666667],[3.805,0.0622222],[3.805,0.0583333],[3.805,0.054902],[3.805,0.0518519],[3.805,0.0491228],[3.805,0.0466667],[3.805,0.0444444],[3.805,0.0424242],[3.805,0.0405797],[3.805,0.0388889],[3.805,0.0373333],[3.805,0.0358974],[3.805,0.0345679],[3.805,0.0333333],[140.0,0.0],[3.951,-0.00555556],[3.951,-0.0056],[3.951,-0.00564516],[3.951,-0.00569106],[3.951,-0.0057377],[3.951,-0.00578512],[3.951,-0.00583333],[3.951,-0.00588235],[3.951,-0.0059322],[3.951,-0.00598291],[3.951,-0.00603448],[3.951,-0.00608696],[3.951,-0.00614035],[3.951,-0.00619469],[3.951,-0.00625],[30.0,0.0],[3.853,-0.00666667],[3.853,-0.00658915],[3.853,-0.00651341],[3.853,-0.00643939],[3.853,-0.00636704],[3.853,-0.0062963],[3.853,-0.00622711],[3.853,-0.00615942],[3.853,-0.00609319],[3.853,-0.00602837],[3.853,-0.00596491],[3.853,-0.00590278],[3.853,-0.00584192],[3.853,-0.00578231],[3.853,-0.00572391],[3.853,-0.00566667],[3.853,-0.00561056],[3.853,-0.00555556],[3.853,-0.00550162],[3.853,-0.00544872],[3.853,-0.00539683],[3.853,-0.00534591],[3.853,-0.00529595],[3.853,-0.00524691],[3.853,-0.00519878],[3.853,-0.00515152],[3.853,-0.00510511],[3.853,-0.00505952],[3.853,-0.00501475],[3.853,-0.00497076],[3.853,-0.00492754],[3.853,-0.00488506],[3.853,-0.0048433],[3.853,-0.00480226],[3.853,-0.0047619],[3.853,-0.00472222],[3.853,-0.0046832],[3.853,-0.00464481],[3.853,-0.00460705],[3.853,-0.00456989],[3.853,-0.00453333],[3.853,-0.00449735],[3.853,-0.00446194],[3.853,-0.00442708],[3.853,-0.00439276],[3.853,-0.00435897],[3.853,-0.0043257],[3.853,-0.00429293],[3.853,-0.00426065],[3.853,-0.00422886],[3.853,-0.00419753],[3.853,-0.00416667],[100.0,0.0],[130.9,-0.004],[45.379,-0.005],[180.0,0.0],[3.644,0.00909091],[3.644,0.00933852],[3.644,0.0096],[3.644,0.00987654],[3.644,0.0101695],[3.644,0.0104803],[3.644,0.0108108],[3.644,0.0111628],[3.644,0.0115385],[3.644,0.0119403],[3.644,0.0123711],[3.644,0.0128342],[3.644,0.0133333],[3.644,0.0138728],[3.644,0.0144578],[3.644,0.0150943],[3.644,0.0157895],[3.644,0.0165517],[3.644,0.0173913],[3.644,0.0183206],[3.644,0.0193548],[3.644,0.0205128],[3.644,0.0218182],[3.644,0.023301],[3.644,0.025],[70.0,0.0],[3.761,0.02],[3.761,0.019],[3.761,0.0180952],[3.761,0.0172727],[3.761,0.0165217],[3.761,0.0158333],[3.761,0.0152],[3.761,0.0146154],[3.761,0.0140741],[3.761,0.0135714],[3.761,0.0131034],[3.761,0.0126667],[3.761,0.0122581],[3.761,0.011875],[3.761,0.0115152],[3.761,0.0111765],[3.761,0.0108571],[3.761,0.0105556],[3.761,0.0102703],[3.761,0.01],[3.83,0.0125],[3.83,0.012749],[3.83,0.0130081],[3.83,0.013278],[3.83,0.0135593],[3.83,0.0138528],[3.83,0.0141593],[3.83,0.0144796],[3.83,0.0148148],[3.83,0.0151659],[3.83,0.015534],[3.83,0.0159204],[3.83,0.0163265],[3.83,0.0167539],[3.83,0.0172043],[3.83,0.0176796],[3.83,0.0181818],[3.909,0.00285714],[3.909,0.002886],[3.909,0.00291545],[3.909,0.00294551],[3.909,0.00297619],[3.909,0.00300752],[3.909,0.00303951],[3.909,0.0030722],[3.909,0.00310559],[3.909,0.00313972],[3.909,0.0031746],[3.909,0.00321027],[3.909,0.00324675],[3.909,0.00328407],[3.909,0.00332226],[3.909,0.00336134],[3.909,0.00340136],[3.909,0.00344234],[3.909,0.00348432],[3.909,0.00352734],[3.909,0.00357143],[3.972,0.000833333],[3.972,0.000830861],[3.972,0.000828402],[3.972,0.000825959],[3.972,0.000823529],[3.972,0.000821114],[3.972,0.000818713],[3.972,0.000816327],[3.972,0.000813953],[3.972,0.000811594],[3.972,0.000809249],[3.972,0.000806916],[3.972,0.000804598],[3.972,0.000802292],[3.972,0.0008],[3.972,0.000797721],[3.972,0.000795455],[3.972,0.000793201],[3.972,0.00079096],[3.972,0.000788732],[3.972,0.000786517],[3.972,0.000784314],[3.972,0.000782123],[3.972,0.000779944],[3.972,0.000777778],[3.972,0.000775623],[3.972,0.000773481],[3.972,0.00077135],[3.972,0.000769231],[3.972,0.000767123],[3.972,0.000765027],[3.972,0.000762943],[3.972,0.00076087],[3.972,0.000758808],[3.972,0.000756757],[3.972,0.000754717],[3.972,0.000752688],[3.972,0.00075067],[3.972,0.000748663],[3.972,0.000746667],[3.972,0.000744681],[3.972,0.000742706],[3.972,0.000740741],[3.972,0.000738786],[3.972,0.000736842],[3.972,0.000734908],[3.972,0.000732984],[3.972,0.00073107],[3.972,0.000729167],[3.972,0.000727273],[3.972,0.000725389],[3.972,0.000723514],[3.972,0.000721649],[3.972,0.000719794],[3.972,0.000717949],[3.972,0.000716113],[3.972,0.000714286],[3.989,0.00121951],[3.989,0.00122366],[3.989,0.00122783],[3.989,0.00123203],[3.989,0.00123626],[3.989,0.00124052],[3.989,0.00124481],[3.989,0.00124913],[3.989,0.00125348],[3.989,0.00125786],[3.989,0.00126227],[3.989,0.00126671],[3.989,0.00127119],[3.989,0.00127569],[3.989,0.00128023],[3.989,0.0012848],[3.989,0.0012894],[3.989,0.00129403],[3.989,0.0012987],[3.989,0.0013034],[3.989,0.00130814],[3.989,0.00131291],[3.989,0.00131772],[3.989,0.00132256],[3.989,0.00132743],[3.989,0.00133235],[3.989,0.0013373],[3.989,0.00134228],[3.989,0.00134731],[3.989,0.00135237],[3.989,0.00135747],[3.989,0.0013626],[3.989,0.00136778],[3.989,0.001373],[3.989,0.00137825],[3.989,0.00138355],[3.989,0.00138889],[99.484,-0.00105263],[49.742,0.00105263],[300.0,0.0],[73.304,0.00333333],[3.783,0.00555556],[3.783,0.00543933],[3.783,0.00532787],[3.783,0.00522088],[3.783,0.00511811],[3.783,0.00501931],[3.783,0.00492424],[3.783,0.00483271],[3.783,0.00474453],[3.783,0.0046595],[3.783,0.00457746],[3.783,0.00449827],[3.783,0.00442177],[3.783,0.00434783],[3.783,0.00427632],[3.783,0.00420712],[3.783,0.00414013],[3.783,0.00407524],[3.783,0.00401235],[3.783,0.00395137],[3.783,0.00389222],[3.783,0.00383481],[3.783,0.00377907],[3.783,0.00372493],[3.783,0.00367232],[3.783,0.00362117],[3.783,0.00357143],[3.783,0.00352304],[3.783,0.00347594],[3.783,0.00343008],[3.783,0.00338542],[3.783,0.0033419],[3.783,0.00329949],[3.783,0.00325815],[3.783,0.00321782],[3.783,0.00317848],[3.783,0.0031401],[3.783,0.00310263],[3.783,0.00306604],[3.783,0.0030303],[3.783,0.00299539],[3.783,0.00296128],[3.783,0.00292793],[3.783,0.00289532],[3.783,0.00286344],[3.783,0.00283224],[3.783,0.00280172],[3.783,0.00277186],[3.783,0.00274262],[3.783,0.00271399],[3.783,0.00268595],[3.783,0.00265849],[3.783,0.00263158],[54.978,0.00222222],[140.0,0.0],[3.793,-0.025],[3.793,-0.023913],[3.793,-0.0229167],[3.793,-0.022],[3.793,-0.0211538],[3.793,-0.0203704],[3.793,-0.0196429],[3.793,-0.0189655],[3.793,-0.0183333],[3.793,-0.0177419],[3.793,-0.0171875],[3.793,-0.0166667],[3.541,0.00555556],[3.541,0.00572139],[3.541,0.00589744],[3.541,0.00608466],[3.541,0.00628415],[3.541,0.00649718],[3.541,0.00672515],[3.541,0.0069697],[3.541,0.0072327],[3.541,0.00751634],[3.541,0.00782313],[3.541,0.00815603],[3.541,0.00851852],[3.541,0.00891473],[3.541,0.00934959],[3.541,0.00982906],[3.541,0.0103604],[3.541,0.0109524],[3.541,0.0116162],[3.541,0.0123656],[3.541,0.0132184],[3.541,0.0141975],[3.541,0.0153333],[3.541,0.0166667],[3.912,-0.00666667],[3.912,-0.00659341],[3.912,-0.00652174],[3.912,-0.00645161],[3.912,-0.00638298],[3.912,-0.00631579],[3.912,-0.00625],[3.912,-0.00618557],[3.912,-0.00612245],[3.912,-0.00606061],[3.912,-0.006],[3.912,-0.00594059],[3.912,-0.00588235],[3.912,-0.00582524],[3.912,-0.00576923],[3.912,-0.00571429],[3.912,-0.00566038],[3.912,-0.00560748],[3.912,-0.00555556],[3.912,-0.00550459],[3.912,-0.00545455],[3.912,-0.00540541],[3.912,-0.00535714],[3.912,-0.00530973],[3.912,-0.00526316],[3.912,-0.00521739],[3.912,-0.00517241],[3.912,-0.00512821],[3.912,-0.00508475],[3.912,-0.00504202],[3.912,-0.005],[3.916,-0.00588235],[3.916,-0.00584988],[3.916,-0.00581777],[3.916,-0.00578601],[3.916,-0.00575459],[3.916,-0.00572351],[3.916,-0.00569277],[3.916,-0.00566235],[3.916,-0.00563226],[3.916,-0.00560248],[3.916,-0.00557302],[3.916,-0.00554387],[3.916,-0.00551502],[3.916,-0.00548647],[3.916,-0.00545821],[3.916,-0.00543024],[3.916,-0.00540256],[3.916,-0.00537516],[3.916,-0.00534803],[3.916,-0.00532118],[3.916,-0.0052946],[3.916,-0.00526828],[3.916,-0.00524222],[3.916,-0.00521641],[3.916,-0.00519086],[3.916,-0.00516556],[3.916,-0.00514051],[3.916,-0.00511569],[3.916,-0.00509112],[3.916,-0.00506678],[3.916,-0.00504267],[3.916,-0.00501879],[3.916,-0.00499513],[3.916,-0.0049717],[3.916,-0.00494849],[3.916,-0.00492549],[3.916,-0.0049027],[3.916,-0.00488012],[3.916,-0.00485775],[3.916,-0.00483559],[421.2,0.0]],"turn":0.0,"width":12.0,"z":[[0.0,10.0],[13.636,9.9767],[27.273,9.9128],[40.909,9.8174],[54.545,9.6995],[68.182,9.568],[81.818,9.432],[95.455,9.3005],[109.091,9.1826],[122.727,9.0872],[136.364,9.0233],[150.0,9.0],[166.364,8.9534],[182.727,8.8257],[199.091,8.6349],[215.455,8.3989],[231.818,8.136],[248.182,7.864],[264.545,7.6011],[280.909,7.3651],[297.273,7.1743],[313.636,7.0466],[330.0,7.0],[519.067,7.0],[522.858,7.01],[526.65,7.0383],[530.441,7.0824],[534.233,7.14],[538.024,7.2086],[541.816,7.2858],[545.607,7.369],[549.399,7.4559],[553.19,7.5441],[556.982,7.631],[560.773,7.7142],[564.565,7.7914],[568.357,7.86],[572.148,7.9176],[575.94,7.9617],[579.731,7.99],[583.523,8.0],[587.387,8.0127],[591.252,8.0486],[595.117,8.104],[598.982,8.1754],[602.846,8.2593],[606.711,8.352],[610.576,8.4501],[614.441,8.5499],[618.305,8.648],[622.17,8.7407],[626.035,8.8246],[629.899,8.896],[633.764,8.9514],[637.629,8.9873],[641.494,9.0],[894.4,9.0],[897.335,9.0051],[900.271,9.0197],[903.207,9.043],[906.142,9.0741],[909.078,9.1121],[912.014,9.1562],[914.95,9.2056],[917.885,9.2593],[920.821,9.3164],[923.757,9.3762],[926.692,9.4376],[932.564,9.5624],[935.5,9.6238],[938.435,9.6836],[941.371,9.7407],[944.307,9.7944],[947.242,9.8438],[950.178,9.8879],[953.114,9.9259],[956.049,9.957],[958.985,9.9803],[961.921,9.9949],[964.857,10.0],[1049.122,10.0],[1053.084,10.0114],[1057.046,10.0446],[1061.009,10.098],[1064.971,10.1701],[1068.933,10.2593],[1072.895,10.364],[1076.858,10.4827],[1080.82,10.6139],[1084.782,10.756],[1088.744,10.9074],[1092.707,11.0666],[1096.669,11.232],[1100.631,11.4021],[1104.593,11.5753],[1112.518,11.9247],[1116.48,12.0979],[1120.442,12.268],[1124.404,12.4334],[1128.367,12.5926],[1132.329,12.744],[1136.291,12.8861],[1140.253,13.0173],[1144.216,13.136],[1148.178,13.2407],[1152.14,13.3299],[1156.102,13.402],[1160.065,13.4554],[1164.027,13.4886],[1167.989,13.5],[1216.56,13.5],[1219.631,13.4983],[1222.702,13.4932],[1225.773,13.4851],[1228.844,13.4741],[1231.915,13.4605],[1234.986,13.4446],[1238.057,13.4267],[1241.128,13.4068],[1244.199,13.3854],[1247.27,13.3626],[1250.341,13.3388],[1253.412,13.314],[1256.483,13.2887],[1259.555,13.2629],[1262.626,13.2371],[1265.697,13.2113],[1268.768,13.186],[1271.839,13.1612],[1274.91,13.1374],[1277.981,13.1146],[1281.052,13.0932],[1284.123,13.0733],[1287.194,13.0554],[1290.265,13.0395],[1293.336,13.0259],[1296.407,13.0149],[1299.478,13.0068],[1302.549,13.0017],[1305.62,13.0],[1309.381,12.9928],[1313.142,12.972],[1316.902,12.9393],[1320.663,12.896],[1324.423,12.8438],[1328.184,12.784],[1331.945,12.7183],[1335.705,12.648],[1339.466,12.5747],[1346.987,12.4252],[1350.748,12.352],[1354.509,12.2817],[1358.269,12.216],[1362.03,12.1562],[1365.791,12.104],[1369.551,12.0608],[1373.312,12.028],[1377.073,12.0072],[1380.833,12.0],[1389.167,11.9259],[1397.5,11.7407],[1414.167,11.2593],[1422.5,11.0741],[1430.833,11.0],[1434.809,11.0076],[1438.785,11.0299],[1442.761,11.0659],[1446.738,11.1148],[1450.714,11.1756],[1454.69,11.2473],[1458.666,11.3291],[1462.642,11.4201],[1466.618,11.5193],[1470.594,11.6259],[1474.57,11.7389],[1478.546,11.8573],[1482.522,11.9804],[1486.498,12.1071],[1490.474,12.2365],[1494.45,12.3678],[1502.403,12.6322],[1506.379,12.7635],[1510.355,12.8929],[1514.331,13.0196],[1518.307,13.1427],[1522.283,13.2611],[1526.259,13.3741],[1530.235,13.4807],[1534.211,13.5799],[1538.187,13.6709],[1542.163,13.7527],[1546.139,13.8244],[1550.115,13.8852],[1554.091,13.9341],[1558.068,13.9701],[1562.044,13.9924],[1566.02,14.0],[1569.948,14.0005],[1573.875,14.0019],[1577.803,14.0043],[1581.731,14.0076],[1585.659,14.0118],[1589.587,14.0168],[1593.514,14.0227],[1597.442,14.0294],[1601.37,14.0369],[1605.298,14.0451],[1609.226,14.0541],[1613.153,14.0637],[1617.081,14.0741],[1621.009,14.0851],[1624.937,14.0967],[1628.865,14.109],[1632.792,14.1218],[1636.72,14.1352],[1640.648,14.1491],[1644.576,14.1635],[1648.504,14.1784],[1652.431,14.1938],[1656.359,14.2096],[1660.287,14.2258],[1664.215,14.2423],[1668.143,14.2593],[1672.07,14.2765],[1675.998,14.2941],[1679.926,14.3119],[1683.854,14.33],[1687.782,14.3483],[1691.709,14.3668],[1695.637,14.3855],[1699.565,14.4044],[1703.493,14.4233],[1707.421,14.4424],[1711.349,14.4616],[1715.276,14.4808],[1723.132,14.5192],[1727.06,14.5384],[1730.988,14.5576],[1734.915,14.5767],[1738.843,14.5956],[1742.771,14.6145],[1746.699,14.6332],[1750.627,14.6517],[1754.554,14.67],[1758.482,14.6881],[1762.41,14.7059],[1766.338,14.7235],[1770.266,14.7407],[1774.193,14.7577],[1778.121,14.7742],[1782.049,14.7904],[1785.977,14.8062],[1789.905,14.8216],[1793.832,14.8365],[1797.76,14.8509],[1801.688,14.8648],[1805.616,14.8782],[1809.544,14.891],[1813.471,14.9033],[1817.399,14.9149],[1821.327,14.9259],[1825.255,14.9363],[1829.183,14.9459],[1833.11,14.9549],[1837.038,14.9631],[1840.966,14.9706],[1844.894,14.9773],[1848.822,14.9832],[1852.75,14.9882],[1856.677,14.9924],[1860.605,14.9957],[1864.533,14.9981],[1868.461,14.9995],[1872.389,15.0],[1945.692,15.0],[1954.978,14.9125],[1964.264,14.6676],[1973.55,14.2915],[1982.835,13.8105],[1992.121,13.2507],[2001.407,12.6385],[2019.978,11.3615],[2029.264,10.7493],[2038.55,10.1895],[2047.835,9.7085],[2057.121,9.3324],[2066.407,9.0875],[2075.692,9.0],[2131.857,9.0],[2141.088,8.9832],[2150.318,8.9363],[2159.549,8.8648],[2168.78,8.7742],[2178.011,8.67],[2187.241,8.5576],[2196.472,8.4424],[2205.703,8.33],[2214.934,8.2258],[2224.165,8.1352],[2233.395,8.0637],[2242.626,8.0168],[2251.857,8.0],[2293.486,8.0],[2307.122,7.8835],[2320.758,7.5642],[2334.395,7.0872],[2348.031,6.4974],[2361.667,5.84],[2375.304,5.16],[2388.94,4.5026],[2402.577,3.9128],[2416.213,3.4358],[2429.849,3.1165],[2443.486,3.0],[2457.122,3.1397],[2470.758,3.5229],[2484.395,4.0954],[2498.031,4.8032],[2511.667,5.592],[2525.304,6.408],[2538.94,7.1968],[2552.577,7.9046],[2566.213,8.4771],[2579.849,8.8603],[2593.486,9.0],[2597.329,9.014],[2601.172,9.0545],[2605.015,9.1192],[2608.859,9.2058],[2612.702,9.312],[2616.545,9.4355],[2620.388,9.5739],[2624.232,9.725],[2628.075,9.8865],[2631.918,10.056],[2635.761,10.2313],[2639.604,10.41],[2643.448,10.59],[2647.291,10.7687],[2651.134,10.944],[2654.977,11.1135],[2658.821,11.275],[2662.664,11.4261],[2666.507,11.5645],[2670.35,11.688],[2674.194,11.7942],[2678.037,11.8808],[2681.88,11.9455],[2685.723,11.986],[2689.567,12.0],[2693.129,12.008],[2696.692,12.0309],[2700.255,12.0669],[2703.818,12.1143],[2707.381,12.1713],[2710.944,12.2362],[2714.507,12.3072],[2718.07,12.3826],[2721.633,12.4606],[2725.196,12.5394],[2728.758,12.6174],[2732.321,12.6928],[2735.884,12.7638],[2739.447,12.8287],[2743.01,12.8857],[2746.573,12.9331],[2750.136,12.9691],[2753.699,12.992],[2757.262,13.0],[2761.067,13.0255],[2764.871,13.0972],[2768.676,13.208],[2772.481,13.3508],[2776.286,13.5185],[2780.091,13.704],[2783.896,13.9001],[2787.701,14.0999],[2791.506,14.296],[2795.311,14.4815],[2799.115,14.6492],[2802.92,14.792],[2806.725,14.9028],[2810.53,14.9745],[2814.335,15.0],[3043.598,15.0],[3047.451,14.9967],[3051.305,14.987],[3055.158,14.9712],[3059.012,14.9495],[3062.865,14.9221],[3066.719,14.8894],[3070.572,14.8515],[3074.425,14.8088],[3078.279,14.7615],[3082.132,14.7098],[3085.986,14.6541],[3089.839,14.5944],[3093.693,14.5312],[3097.546,14.4647],[3101.4,14.3951],[3105.253,14.3227],[3109.106,14.2477],[3112.96,14.1705],[3116.813,14.0911],[3120.667,14.01],[3124.52,13.9274],[3128.374,13.8434],[3132.227,13.7585],[3136.081,13.6727],[3139.934,13.5865],[3147.641,13.4135],[3151.494,13.3273],[3155.348,13.2415],[3159.201,13.1566],[3163.055,13.0726],[3166.908,12.99],[3170.762,12.9089],[3174.615,12.8295],[3178.468,12.7523],[3182.322,12.6773],[3186.175,12.6049],[3190.029,12.5353],[3193.882,12.4688],[3197.736,12.4056],[3201.589,12.3459],[3205.443,12.2902],[3209.296,12.2385],[3213.15,12.1912],[3217.003,12.1485],[3220.856,12.1106],[3224.71,12.0779],[3228.563,12.0505],[3232.417,12.0288],[3236.27,12.013],[3240.124,12.0033],[3243.977,12.0],[3253.068,11.9767],[3262.159,11.9128],[3271.25,11.8174],[3280.341,11.6995],[3289.432,11.568],[3298.523,11.432],[3307.613,11.3005],[3316.704,11.1826],[3325.795,11.0872],[3334.886,11.0233],[3343.977,11.0],[3347.944,11.0027],[3351.91,11.0106],[3355.877,11.0233],[3359.844,11.0405],[3363.81,11.0619],[3367.777,11.0872],[3371.744,11.1159],[3375.71,11.1478],[3379.677,11.1826],[3383.644,11.2198],[3387.61,11.2593],[3391.577,11.3005],[3395.544,11.3433],[3399.51,11.3872],[3403.477,11.432],[3407.444,11.4773],[3411.41,11.5227],[3415.377,11.568],[3419.344,11.6128],[3423.31,11.6567],[3427.277,11.6995],[3431.244,11.7407],[3435.21,11.7802],[3439.177,11.8174],[3443.144,11.8522],[3447.11,11.8841],[3451.077,11.9128],[3455.044,11.9381],[3459.01,11.9595],[3462.977,11.9767],[3466.943,11.9894],[3470.91,11.9973],[3474.877,12.0],[3520.255,12.0],[3536.619,11.9534],[3552.983,11.8257],[3569.346,11.6349],[3585.71,11.3989],[3602.074,11.136],[3618.437,10.864],[3634.801,10.6011],[3651.164,10.3651],[3667.528,10.1743],[3683.892,10.0466],[3700.255,10.0],[3703.899,9.9907],[3707.543,9.9636],[3711.187,9.9205],[3714.831,9.8628],[3718.475,9.792],[3722.119,9.7097],[3725.763,9.6174],[3729.407,9.5167],[3733.051,9.409],[3736.695,9.296],[3740.339,9.1791],[3743.983,9.06],[3747.627,8.94],[3751.271,8.8209],[3754.915,8.704],[3758.559,8.591],[3762.203,8.4833],[3765.847,8.3826],[3769.491,8.2903],[3773.135,8.208],[3776.779,8.1372],[3780.423,8.0795],[3784.067,8.0364],[3787.711,8.0093],[3791.355,8.0],[3800.105,7.9141],[3808.855,7.6875],[3817.605,7.3672],[3835.105,6.6328],[3843.855,6.3125],[3852.605,6.0859],[3861.355,6.0],[3865.115,5.9928],[3868.876,5.972],[3872.637,5.9393],[3876.397,5.896],[3880.158,5.8438],[3883.919,5.784],[3887.679,5.7182],[3891.44,5.648],[3895.201,5.5747],[3902.722,5.4253],[3906.483,5.352],[3910.243,5.2818],[3914.004,5.216],[3917.765,5.1562],[3921.525,5.104],[3925.286,5.0608],[3929.046,5.028],[3932.807,5.0072],[3936.568,5.0],[3940.398,4.9801],[3944.229,4.9235],[3948.059,4.8351],[3951.889,4.7199],[3955.72,4.5827],[3959.55,4.4285],[3963.38,4.262],[3967.211,4.0881],[3971.041,3.9119],[3974.871,3.738],[3978.702,3.5715],[3982.532,3.4173],[3986.363,3.2801],[3990.193,3.1649],[3994.023,3.0765],[3997.854,3.0199],[4001.684,3.0],[4005.593,2.9934],[4009.502,2.9745],[4013.411,2.9446],[4017.321,2.905],[4021.23,2.8569],[4025.139,2.8017],[4029.048,2.7407],[4032.957,2.6752],[4036.866,2.6064],[4040.776,2.5357],[4044.685,2.4643],[4048.594,2.3936],[4052.503,2.3248],[4056.412,2.2593],[4060.321,2.1983],[4064.23,2.1431],[4068.14,2.095],[4072.049,2.0554],[4075.958,2.0255],[4079.867,2.0066],[4083.776,2.0],[4087.749,2.0009],[4091.721,2.0036],[4095.693,2.008],[4099.666,2.0141],[4103.638,2.0217],[4107.611,2.0309],[4111.583,2.0415],[4115.556,2.0536],[4119.528,2.0669],[4123.5,2.0815],[4127.473,2.0974],[4131.445,2.1143],[4135.418,2.1323],[4139.39,2.1513],[4143.363,2.1713],[4147.335,2.1921],[4151.307,2.2138],[4155.28,2.2362],[4159.252,2.2593],[4163.225,2.2829],[4167.197,2.3072],[4171.17,2.3319],[4175.142,2.3571],[4179.114,2.3826],[4183.087,2.4084],[4187.059,2.4344],[4191.032,2.4606],[4195.004,2.4868],[4198.977,2.5132],[4202.949,2.5394],[4206.921,2.5656],[4210.894,2.5916],[4214.866,2.6174],[4218.839,2.6429],[4222.811,2.6681],[4226.784,2.6928],[4230.756,2.7171],[4234.729,2.7407],[4238.701,2.7638],[4242.673,2.7862],[4246.646,2.8079],[4250.618,2.8287],[4254.591,2.8487],[4258.563,2.8677],[4262.536,2.8857],[4266.508,2.9026],[4270.48,2.9185],[4274.453,2.9331],[4278.425,2.9464],[4282.398,2.9585],[4286.37,2.9691],[4290.343,2.9783],[4294.315,2.9859],[4298.287,2.992],[4302.26,2.9964],[4306.232,2.9991],[4310.205,3.0],[4314.194,3.0215],[4318.184,3.0845],[4322.173,3.1866],[4326.163,3.3254],[4330.152,3.4985],[4334.141,3.7036],[4338.131,3.9383],[4342.12,4.2003],[4346.11,4.4872],[4350.099,4.7965],[4354.089,5.126],[4358.078,5.4733],[4362.068,5.836],[4366.057,6.2117],[4370.047,6.598],[4374.036,6.9927],[4378.025,7.3932],[4382.015,7.7973],[4386.004,8.2027],[4389.994,8.6068],[4393.983,9.0073],[4397.973,9.402],[4401.962,9.7883],[4405.952,10.164],[4409.941,10.5267],[4413.931,10.874],[4417.92,11.2035],[4421.909,11.5128],[4425.899,11.7997],[4429.888,12.0617],[4433.878,12.2964],[4437.867,12.5015],[4441.857,12.6746],[4445.846,12.8134],[4449.836,12.9155],[4453.825,12.9785],[4457.814,13.0],[4461.794,13.0047],[4465.773,13.0182],[4469.753,13.0397],[4473.732,13.0686],[4477.711,13.104],[4481.691,13.1452],[4485.67,13.1913],[4489.649,13.2417],[4493.629,13.2955],[4497.608,13.352],[4501.587,13.4104],[4505.567,13.47],[4509.546,13.53],[4513.525,13.5896],[4517.505,13.648],[4521.484,13.7045],[4525.463,13.7583],[4529.443,13.8087],[4533.422,13.8548],[4537.402,13.896],[4541.381,13.9314],[4545.36,13.9603],[4549.34,13.9818],[4553.319,13.9953],[4557.298,14.0],[4980.344,14.0],[4984.127,14.0011],[4987.91,14.0042],[4991.693,14.0092],[4995.477,14.0162],[4999.26,14.025],[5003.043,14.0355],[5006.826,14.0477],[5010.609,14.0615],[5014.392,14.0767],[5018.176,14.0934],[5021.959,14.1113],[5025.742,14.1306],[5029.525,14.151],[5033.308,14.1725],[5037.091,14.195],[5040.875,14.2184],[5044.658,14.2426],[5048.441,14.2677],[5052.224,14.2934],[5056.007,14.3197],[5059.79,14.3466],[5063.573,14.3739],[5067.357,14.4015],[5071.14,14.4295],[5074.923,14.4576],[5078.706,14.4859],[5082.489,14.5141],[5086.272,14.5424],[5090.056,14.5705],[5093.839,14.5985],[5097.622,14.6261],[5101.405,14.6534],[5105.188,14.6803],[5108.971,14.7066],[5112.755,14.7323],[5116.538,14.7574],[5120.321,14.7816],[5124.104,14.805],[5127.887,14.8275],[5131.67,14.849],[5135.453,14.8694],[5139.237,14.8887],[5143.02,14.9066],[5146.803,14.9233],[5150.586,14.9385],[5154.369,14.9523],[5158.152,14.9645],[5161.936,14.975],[5165.719,14.9838],[5169.502,14.9908],[5173.285,14.9958],[5177.068,14.9989],[5180.851,15.0],[5235.829,15.0],[5248.557,14.9767],[5261.284,14.9128],[5274.011,14.8174],[5286.738,14.6995],[5299.466,14.568],[5312.193,14.432],[5324.92,14.3005],[5337.647,14.1826],[5350.375,14.0872],[5363.102,14.0233],[5375.829,14.0],[5379.622,13.9803],[5383.415,13.9259],[5387.208,13.8438],[5391.0,13.7407],[5394.793,13.6238],[5402.379,13.3762],[5406.171,13.2593],[5409.964,13.1562],[5413.757,13.0741],[5417.55,13.0197],[5421.342,13.0],[5506.332,13.0],[5510.245,12.9969],[5514.157,12.9881],[5518.069,12.9737],[5521.982,12.9543],[5525.894,12.9303],[5529.806,12.9021],[5533.719,12.8701],[5537.631,12.8346],[5541.543,12.7961],[5545.455,12.755],[5549.368,12.7116],[5553.28,12.6665],[5557.192,12.6199],[5561.105,12.5724],[5565.017,12.5242],[5568.929,12.4758],[5572.842,12.4276],[5576.754,12.3801],[5580.666,12.3335],[5584.578,12.2884],[5588.491,12.245],[5592.403,12.2039],[5596.315,12.1654],[5600.228,12.1299],[5604.14,12.0979],[5608.052,12.0697],[5611.965,12.0457],[5615.877,12.0263],[5619.789,12.0119],[5623.701,12.0031],[5627.614,12.0],[5631.53,11.9982],[5635.446,11.9928],[5639.362,11.984],[5643.279,11.972],[5647.195,11.957],[5651.111,11.9392],[5655.027,11.9188],[5658.944,11.896],[5662.86,11.8709],[5666.776,11.8438],[5670.692,11.8147],[5674.608,11.784],[5678.525,11.7518],[5682.441,11.7183],[5686.357,11.6836],[5690.273,11.648],[5694.19,11.6117],[5698.106,11.5747],[5702.022,11.5375],[5709.855,11.4625],[5713.771,11.4252],[5717.687,11.3883],[5721.603,11.352],[5725.519,11.3164],[5729.436,11.2818],[5733.352,11.2482],[5737.268,11.216],[5741.184,11.1853],[5745.101,11.1562],[5749.017,11.1291],[5752.933,11.104],[5756.849,11.0812],[5760.766,11.0608],[5764.682,11.043],[5768.598,11.028],[5772.514,11.016],[5776.43,11.0072],[5780.347,11.0018],[5784.263,11.0],[5816.081,10.9767],[5847.899,10.9128],[5879.717,10.8174],[5911.536,10.6995],[5943.354,10.568],[5975.172,10.432],[6006.99,10.3005],[6038.808,10.1826],[6070.627,10.0872],[6102.445,10.0233],[6134.263,10.0],[6205.463,10.0]]}
}}'''

EMBEDDED_TRACK_TUNE= r'''{"format": 1, "_source": "tools/tune_tracks.py (specs 0049, 0050): corrections of the plan of spec 0048 per track; s = m from the start line, f = grip factor, b = braking factor, m = change of path_margin (m); optional k = factor of map_tune_k, below = map_below for the track; optional solo = entry for driving alone (spec 0059)", "tracks": {
"road/aalborg": {"len":2587.545,"s":[7.5,127.5,187.5,195.6,200.5,218.8,315.0,375.0,385.0,391.0,410.0,433.8,472.5,481.9,487.5,502.5,519.4,547.5,551.9,554.5,565.0,578.1,600.0,620.0,632.0,655.0,742.5,802.5,862.5,1152.5,1182.5,1305.0,1365.0,1380.0,1389.0,1410.0,1532.5,1592.5,1612.5,1624.5,1647.5,1802.5,1862.5,1866.9,1869.5,1876.0,1883.1,1895.0,1903.8,1909.0,1927.5,1956.2,2000.0,2010.0,2016.0,2035.0,2155.0,2215.0,2225.0,2231.0,2250.0,2283.8,2332.5,2392.5,2565.0],"f":[1.2253,1.2253,1.2253,1.2253,1.2253,1.6054,1.6054,1.6054,1.6054,1.6054,1.6414,1.6414,1.6414,1.6414,1.6414,1.3545,1.3545,1.3545,1.3545,1.3545,1.3726,1.3726,1.3726,1.3726,1.3726,1.26,1.26,1.26,1.26,1.26,1.4313,1.4313,1.4313,1.4313,1.4313,1.4514,1.4514,1.4514,1.4514,1.4514,1.4099,1.4099,1.4099,1.4099,1.4099,1.7811,1.7811,1.7811,1.7811,1.7811,1.1096,1.1096,1.1096,1.1096,1.1096,1.4977,1.4977,1.4977,1.4977,1.4977,1.2086,1.2086,1.2086,1.2086,1.2086],"b":[1.3534,1.3534,1.3534,1.3534,1.3534,0.9885,0.9885,0.9885,0.9885,0.9885,0.6638,0.6638,0.6638,0.6638,0.6638,1.1076,1.1076,1.1076,1.1076,1.1076,0.8601,0.8601,0.8601,0.8601,0.8601,0.7602,0.7602,0.7602,0.7602,0.7602,0.9662,0.9662,0.9662,0.9662,0.9662,0.9175,0.9175,0.9175,0.9175,0.9175,1.2747,1.2747,1.2747,1.2747,1.2747,0.5317,0.5317,0.5317,0.5317,0.5317,0.9689,0.9689,0.9689,0.9689,0.9689,0.8357,0.8357,0.8357,0.8357,0.8357,1.2427,1.2427,1.2427,1.2427,1.2427],"m":[-0.658,-0.265,-0.35,-0.796,-0.719,-0.719,-0.642,-1.016,-0.474,-0.661,-0.849,-0.849,0.514,0.586,-0.009,-0.603,-0.603,-0.077,0.063,0.113,0.162,0.162,-0.162,-0.313,-0.422,-0.422,-0.531,-0.506,-0.453,-0.729,-0.729,-1.004,-1.002,0.079,-0.349,-0.349,-0.778,-0.646,-1.055,-0.884,-0.884,-0.714,0.138,-0.23,-0.576,-0.922,-0.922,-1.056,-0.74,-0.895,-1.051,-1.051,-0.518,-0.633,-0.636,-0.636,-0.638,-0.14,1.007,0.169,-0.668,-0.668,-0.469,-1.051,-0.658],"solo":{"s":[7.5,127.5,187.5,190.8,195.6,200.5,218.8,315.0,375.0,379.0,385.0,391.0,410.0,433.8,472.5,476.2,481.9,487.5,502.5,519.4,547.5,549.2,551.9,554.5,565.0,578.1,600.0,608.0,620.0,632.0,655.0,742.5,802.5,817.5,862.5,1152.5,1182.5,1305.0,1365.0,1371.0,1380.0,1389.0,1410.0,1532.5,1592.5,1600.5,1612.5,1624.5,1647.5,1802.5,1862.5,1864.2,1866.9,1869.5,1876.0,1883.1,1895.0,1898.5,1903.8,1909.0,1927.5,1956.2,2000.0,2004.0,2010.0,2016.0,2035.0,2155.0,2215.0,2219.0,2225.0,2231.0,2250.0,2283.8,2332.5,2347.5,2392.5,2565.0],"f":[1.1388,1.1388,1.1388,1.1075,1.1075,1.1075,1.6442,1.6442,1.6442,1.735,1.735,1.735,1.5851,1.5851,1.5851,1.9452,1.9452,1.9452,1.4417,1.4417,1.4417,1.5095,1.5095,1.5095,1.4739,1.4739,1.4739,1.5621,1.5621,1.5621,1.3236,1.3236,1.3236,1.4233,1.4233,1.4233,1.4034,1.4034,1.4034,1.4132,1.4132,1.4132,1.6207,1.6207,1.6207,1.7303,1.7303,1.7303,1.4376,1.4376,1.4376,1.8686,1.8686,1.8686,1.6427,1.6427,1.6427,1.7478,1.7478,1.7478,1.093,1.093,1.093,1.1515,1.1515,1.1515,1.4643,1.4643,1.4643,1.7226,1.7226,1.7226,1.0551,1.0551,1.0551,1.3741,1.3741,1.3741],"b":[1.3831,1.3831,1.3831,1.3831,1.3831,1.3831,0.9288,0.9288,0.9288,0.9288,0.9288,0.9288,0.6878,0.6878,0.6878,0.6878,0.6878,0.6878,1.1466,1.1466,1.1466,1.1466,1.1466,1.1466,0.7612,0.7612,0.7612,0.7612,0.7612,0.7612,0.64,0.64,0.64,0.64,0.64,0.64,0.9782,0.9782,0.9782,0.9782,0.9782,0.9782,0.8503,0.8503,0.8503,0.8503,0.8503,0.8503,1.3007,1.3007,1.3007,1.3007,1.3007,1.3007,0.5332,0.5332,0.5332,0.5332,0.5332,0.5332,1.0012,1.0012,1.0012,1.0012,1.0012,1.0012,0.8678,0.8678,0.8678,0.8678,0.8678,0.8678,0.9814,0.9814,0.9814,0.9814,0.9814,0.9814],"m":[-1.122,-0.692,-0.209,-0.505,-0.948,-0.868,-0.868,-0.788,-1.348,-1.097,-0.719,-0.682,-0.645,-0.645,0.306,0.12,-0.16,-0.487,-0.814,-0.814,-0.322,-0.255,-0.154,-0.171,-0.188,-0.188,0.205,-0.105,-0.57,-0.738,-0.738,-0.906,-0.882,-0.869,-0.829,-0.936,-0.936,-1.044,-1.118,-0.661,0.025,-0.717,-0.717,-1.459,-0.517,-0.935,-1.564,-0.98,-0.98,-0.397,-0.972,-1.05,-1.166,-1.248,-1.329,-1.329,-1.588,-1.51,-1.392,-1.31,-1.228,-1.228,-1.048,-0.743,-0.285,-0.834,-0.834,-1.383,-0.193,0.181,0.742,0.567,0.391,0.391,-1.577,-1.571,-1.552,-1.122],"k":0.985}},
"road/alpine-1": {"len":6355.642,"s":[197.5,227.5,385.0,445.0,491.2,522.5,552.5,612.5,672.5,692.5,704.5,727.5,760.0,807.5,809.4,810.5,826.2,910.0,970.0,992.5,1006.0,1030.0,1066.2,1117.5,1150.0,1169.5,1197.5,1347.5,1407.5,1440.0,1459.5,1487.5,1517.5,1562.5,1600.0,1622.5,1652.5,1810.0,1870.0,1918.8,1960.5,1974.5,1985.0,2002.5,2060.0,2102.5,2132.5,2350.0,2410.0,2425.0,2434.0,2454.0,2475.0,2510.0,2515.0,2518.0,2530.5,2546.2,2572.5,2617.5,2647.5,2677.5,2752.5,2812.5,2819.4,2823.5,2841.2,2937.5,2997.5,3000.6,3002.5,3016.5,3035.6,3067.5,3076.9,3082.5,3101.2,3237.5,3297.5,3300.6,3302.5,3316.0,3334.4,3365.0,3371.2,3375.0,3388.5,3405.0,3432.5,3441.9,3447.5,3466.0,3488.1,3525.0,3527.5,3529.0,3542.5,3561.2,3592.5,3652.5,4077.5,4107.5,4177.5,4237.5,4297.5,4664.5,4690.5,4710.0,4742.5,4802.5,4892.5,4922.5,5072.5,5132.5,5192.5,5477.5,5507.5,5530.0,5567.5,5612.5,5643.5,5671.5,5692.5,5727.5,5752.5,5767.5,5792.5,5922.5,5982.5,6003.8,6016.5,6040.0,6068.8,6112.5,6172.5],"f":[1.4011,1.3333,1.3333,1.3333,1.3333,1.3333,1.1548,1.1548,1.1548,1.1548,1.1548,1.2794,1.2794,1.2794,1.2794,1.2794,1.5102,1.5102,1.5102,1.5102,1.5102,1.1975,1.1975,1.1975,1.1975,1.1975,1.7056,1.7056,1.7056,1.7056,1.7056,1.1887,1.1887,1.1887,1.1887,1.1887,1.1815,1.1815,1.1815,1.1815,1.1815,1.0396,1.0396,1.0396,1.0396,1.0396,1.3926,1.3926,1.3926,1.3926,1.3926,1.4014,1.4014,1.4014,1.4014,1.4014,1.2439,1.2439,1.2439,1.2439,1.2439,1.3697,1.3697,1.3697,1.3697,1.3697,1.3978,1.3978,1.3978,1.3978,1.3978,1.3225,1.3225,1.3225,1.3225,1.3225,1.7214,1.7214,1.7214,1.7214,1.7214,1.3658,1.3658,1.3658,1.3658,1.3658,1.0,1.0,1.0,1.0,1.0,1.0449,1.0449,1.0449,1.0449,1.0449,1.0616,1.0616,1.0616,1.0616,1.0616,1.0778,1.0778,1.0778,1.0778,1.0778,1.18,1.18,1.18,1.18,1.18,1.2488,1.2488,1.2488,1.2488,1.2488,1.1568,1.1568,1.1568,1.1568,1.1568,1.4113,1.4113,1.4113,1.4113,1.4113,1.1322,1.1322,1.1322,1.1322,1.1322,1.4011,1.4011,1.4011,1.4011],"b":[0.8292,1.3811,1.3811,1.3811,1.3811,1.3811,1.0019,1.0019,1.0019,1.0019,1.0019,0.895,0.895,0.895,0.895,0.895,1.0422,1.0422,1.0422,1.0422,1.0422,0.7711,0.7711,0.7711,0.7711,0.7711,0.8278,0.8278,0.8278,0.8278,0.8278,0.9898,0.9898,0.9898,0.9898,0.9898,1.1229,1.1229,1.1229,1.1229,1.1229,0.9474,0.9474,0.9474,0.9474,0.9474,1.0983,1.0983,1.0983,1.0983,1.0983,0.9031,0.9031,0.9031,0.9031,0.9031,1.0316,1.0316,1.0316,1.0316,1.0316,0.9108,0.9108,0.9108,0.9108,0.9108,0.8231,0.8231,0.8231,0.8231,0.8231,0.9389,0.9389,0.9389,0.9389,0.9389,1.3416,1.3416,1.3416,1.3416,1.3416,1.2872,1.2872,1.2872,1.2872,1.2872,1.0,1.0,1.0,1.0,1.0,1.0112,1.0112,1.0112,1.0112,1.0112,1.1395,1.1395,1.1395,1.1395,1.1395,1.0325,1.0325,1.0325,1.0325,1.0325,0.7128,0.7128,0.7128,0.7128,0.7128,1.1134,1.1134,1.1134,1.1134,1.1134,0.985,0.985,0.985,0.985,0.985,1.3828,1.3828,1.3828,1.3828,1.3828,1.583,1.583,1.583,1.583,1.583,0.8292,0.8292,0.8292,0.8292],"m":[-0.447,-0.447,-1.037,-0.997,-1.051,-0.76,-0.76,-0.47,-0.696,-0.467,0.063,0.592,0.592,-0.366,0.072,-0.421,-0.421,-0.914,-1.048,-0.996,-1.02,-1.043,-1.043,-0.543,-0.767,-0.923,-0.923,-1.08,-0.512,0.345,-0.362,-1.07,-1.07,-0.62,-0.119,-0.553,-0.553,-0.987,-1.035,1.186,0.208,-0.77,-0.77,-0.992,-0.41,-0.276,-0.276,-0.143,-1.052,-1.012,-0.688,-0.363,-0.363,-0.974,-1.04,-1.001,-0.963,-0.963,-0.591,-0.496,-0.529,-0.529,-0.561,0.399,-1.083,-0.227,-0.227,0.629,-0.574,0.252,0.721,1.19,1.19,-0.142,-0.909,-0.298,-0.298,0.313,-0.352,-0.953,-0.602,-0.251,-0.251,-0.387,-0.385,-0.193,0.0,0.0,0.0,0.0,-0.069,-0.139,-0.139,-0.063,-0.11,-0.164,-0.217,-0.217,-0.5,-0.245,0.226,0.226,0.696,0.086,-0.357,-0.501,-0.645,-0.645,-0.089,-0.051,-0.536,-0.536,-1.02,-0.297,-0.118,-0.148,-0.178,-0.178,1.289,-0.998,0.181,1.361,1.361,-0.531,0.25,0.097,0.097,-0.057,-0.327,-0.558,0.446,1.45,1.45,-1.026,0.143],"solo":{"s":[197.5,227.5,385.0,445.0,460.0,491.2,522.5,552.5,612.5,672.5,680.5,692.5,704.5,727.5,760.0,807.5,808.2,809.4,810.5,826.2,910.0,970.0,979.0,992.5,1006.0,1030.0,1066.2,1117.5,1130.5,1150.0,1169.5,1197.5,1347.5,1407.5,1420.5,1440.0,1459.5,1487.5,1517.5,1562.5,1577.5,1600.0,1622.5,1652.5,1810.0,1870.0,1885.0,1918.8,1960.5,1974.5,1985.0,2002.5,2017.5,2060.0,2102.5,2132.5,2350.0,2410.0,2416.0,2425.0,2434.0,2454.0,2475.0,2510.0,2512.0,2515.0,2518.0,2530.5,2546.2,2572.5,2587.5,2617.5,2647.5,2677.5,2752.5,2812.5,2815.2,2819.4,2823.5,2841.2,2937.5,2997.5,2998.8,3000.6,3002.5,3016.5,3035.6,3067.5,3071.2,3076.9,3082.5,3101.2,3237.5,3297.5,3300.6,3302.5,3316.0,3334.4,3365.0,3371.2,3375.0,3388.5,3405.0,3432.5,3436.2,3441.9,3447.5,3466.0,3488.1,3525.0,3526.0,3527.5,3529.0,3542.5,3561.2,3592.5,3607.5,3652.5,4077.5,4107.5,4177.5,4237.5,4252.5,4297.5,4664.5,4690.5,4710.0,4742.5,4757.5,4802.5,4892.5,4922.5,5072.5,5132.5,5147.5,5192.5,5477.5,5507.5,5530.0,5567.5,5582.5,5612.5,5643.5,5671.5,5692.5,5727.5,5737.5,5752.5,5767.5,5792.5,5922.5,5982.5,5991.0,6003.8,6016.5,6040.0,6068.8,6112.5,6172.5],"f":[1.359,1.3155,1.3155,1.3155,1.293,1.293,1.293,1.1482,1.1482,1.1482,1.2233,1.2233,1.2233,1.2537,1.2537,1.2537,1.1397,1.1397,1.1397,1.3796,1.3796,1.3796,1.8812,1.8812,1.8812,1.1778,1.1778,1.1778,1.2072,1.2072,1.2072,1.6513,1.6513,1.6513,1.733,1.733,1.733,1.385,1.385,1.385,1.4597,1.4597,1.4597,1.0201,1.0201,1.0201,1.2155,1.2155,1.2155,0.9167,0.9167,0.9167,1.0616,1.0616,1.0616,1.4198,1.4198,1.4198,1.8053,1.8053,1.8053,1.4496,1.4496,1.4496,1.5082,1.5082,1.5082,1.3484,1.3484,1.3484,1.3011,1.3011,1.3011,1.3269,1.3269,1.3269,1.3339,1.3339,1.3339,1.3771,1.3771,1.3771,1.5508,1.5508,1.5508,1.348,1.348,1.348,1.295,1.295,1.295,1.6696,1.6696,1.6696,1.6696,1.6696,1.3658,1.3658,1.3658,1.3658,1.3658,1.1229,1.1229,1.1229,1.1908,1.1908,1.1908,1.0593,1.0593,1.0593,1.0695,1.0695,1.0695,1.0734,1.0734,1.0734,1.0702,1.0702,1.0702,1.2675,1.2675,1.2675,0.9582,0.9582,0.9582,1.2211,1.2211,1.2211,1.1261,1.1261,1.1261,1.3327,1.3327,1.3327,1.1432,1.1432,1.1432,1.2268,1.2268,1.2268,1.2427,1.2427,1.2427,1.3399,1.3399,1.3399,1.3944,1.3944,1.3944,1.1263,1.1263,1.1263,1.0574,1.0574,1.0574,1.359,1.359,1.359,1.359],"b":[0.8292,1.4306,1.4306,1.4306,1.4306,1.4306,1.4306,0.8855,0.8855,0.8855,0.8855,0.8855,0.8855,0.9758,0.9758,0.9758,0.9758,0.9758,0.9758,1.146,1.146,1.146,1.146,1.146,1.146,0.6073,0.6073,0.6073,0.6073,0.6073,0.6073,0.8458,0.8458,0.8458,0.8458,0.8458,0.8458,1.0785,1.0785,1.0785,1.0785,1.0785,1.0785,1.3126,1.3126,1.3126,1.3126,1.3126,1.3126,1.0126,1.0126,1.0126,1.0126,1.0126,1.0126,1.1055,1.1055,1.1055,1.1055,1.1055,1.1055,0.6303,0.6303,0.6303,0.6303,0.6303,0.6303,0.7357,0.7357,0.7357,0.7357,0.7357,0.7357,0.9895,0.9895,0.9895,0.9895,0.9895,0.9895,0.8007,0.8007,0.8007,0.8007,0.8007,0.8007,1.1346,1.1346,1.1346,1.1346,1.1346,1.1346,1.3416,1.3416,1.3416,1.3416,1.3416,1.2872,1.2872,1.2872,1.2872,1.2872,0.9245,0.9245,0.9245,0.9245,0.9245,0.9245,1.0777,1.0777,1.0777,1.0777,1.0777,1.0777,1.1408,1.1408,1.1408,1.1408,1.1408,1.1408,1.1094,1.1094,1.1094,1.1094,1.1094,1.1094,0.5994,0.5994,0.5994,0.5994,0.5994,0.5994,0.9612,0.9612,0.9612,0.9612,0.9612,0.9612,0.9225,0.9225,0.9225,0.9225,0.9225,0.9225,1.3906,1.3906,1.3906,1.3906,1.3906,1.3906,1.5838,1.5838,1.5838,1.5838,1.5838,1.5838,0.8292,0.8292,0.8292,0.8292],"m":[-0.659,-0.659,-1.461,-1.052,-1.09,-1.17,-0.496,-0.496,0.179,-0.731,-0.56,-0.304,0.475,1.254,1.254,-0.354,0.031,0.608,-0.405,-0.405,-1.417,-0.976,-1.189,-1.508,-1.536,-1.563,-1.563,-0.482,-0.757,-1.169,-1.31,-1.31,-1.45,-0.258,0.344,1.247,-0.16,-1.568,-1.568,-1.476,-0.75,0.338,-0.4,-0.4,-1.138,-1.545,-0.67,1.301,-0.117,-1.536,-1.536,-1.377,-1.131,-0.437,-0.252,-0.252,-0.067,-1.544,-1.511,-1.461,-0.85,-0.24,-0.24,-0.956,-0.931,-0.894,-1.194,-1.494,-1.494,-0.65,-0.59,-0.469,-0.508,-0.508,-0.548,0.433,-0.37,-1.575,-0.269,-0.269,1.037,-0.719,-0.242,0.472,0.741,1.01,1.01,-0.143,-0.648,-1.405,-0.546,-0.546,0.313,-0.352,-0.953,-0.602,-0.251,-0.251,-0.387,-0.385,-0.361,-0.337,-0.337,0.228,0.018,-0.299,-0.117,0.065,0.065,-0.095,-0.117,-0.149,-0.168,-0.187,-0.187,-0.591,-0.495,-0.207,0.638,0.638,1.483,0.191,-0.034,-0.708,-0.681,-0.653,-0.653,-0.215,-0.139,0.089,-0.745,-0.745,-1.58,-0.226,-0.201,-0.126,0.214,0.554,0.554,1.389,0.492,-1.303,0.083,1.469,1.469,-0.617,-0.248,0.304,0.124,0.124,-0.056,-0.299,-0.534,-0.886,0.282,1.45,1.45,-1.026,0.143],"k":1.031}},
"road/alpine-2": {"len":3773.582,"s":[237.5,267.5,435.0,495.0,510.0,555.0,607.5,637.5,670.0,717.5,724.5,735.0,745.5,767.5,932.5,992.5,1007.5,1040.0,1072.5,1102.5,1282.5,1342.5,1351.0,1363.8,1376.5,1400.0,1512.5,1572.5,1580.0,1591.2,1602.5,1625.0,1712.5,1772.5,1778.0,1786.2,1794.5,1815.0,1872.5,1932.5,1935.8,1940.6,1945.5,1963.8,2008.1,2067.5,2069.2,2071.9,2074.5,2091.0,2113.1,2150.0,2165.0,2210.0,2362.5,2392.5,2515.0,2575.0,2578.8,2584.4,2590.0,2608.8,2662.5,2722.5,2727.0,2733.8,2740.5,2760.0,2827.5,2887.5,2889.2,2891.9,2894.5,2907.5,2924.4,2952.5,2956.2,2961.9,2967.5,2986.2,3057.5,3117.5,3129.0,3146.2,3163.5,3190.0,3267.5,3327.5,3328.2,3329.4,3330.5,3346.2,3435.0,3495.0,3510.0,3555.0],"f":[1.5,1.1793,1.1793,1.1793,0.9835,0.9835,0.9835,1.1388,1.1388,1.1388,1.1644,1.1644,1.1644,1.2901,1.2901,1.2901,1.4652,1.4652,1.4652,1.279,1.279,1.279,1.3775,1.3775,1.3775,1.3027,1.3027,1.3027,1.2911,1.2911,1.2911,1.1252,1.1252,1.1252,1.2148,1.2148,1.2148,0.9523,0.9523,0.9523,0.9767,0.9767,0.9767,1.1999,1.1999,1.1999,1.2558,1.2558,1.2558,1.4742,1.4742,1.4742,1.8727,1.8727,1.8727,1.3574,1.3574,1.3574,1.4894,1.4894,1.4894,1.0574,1.0574,1.0574,1.0395,1.0395,1.0395,1.0795,1.0795,1.0795,1.1975,1.1975,1.1975,1.1668,1.1668,1.1668,1.1461,1.1461,1.1461,1.1335,1.1335,1.1335,0.9713,0.9713,0.9713,1.1258,1.1258,1.1258,1.0946,1.0946,1.0946,1.2798,1.2798,1.2798,1.5,1.5],"b":[0.8429,1.0907,1.0907,1.0907,1.0907,1.0907,1.0907,0.95,0.95,0.95,0.95,0.95,0.95,1.075,1.075,1.075,1.075,1.075,1.075,0.5026,0.5026,0.5026,0.5026,0.5026,0.5026,0.7502,0.7502,0.7502,0.7502,0.7502,0.7502,0.8127,0.8127,0.8127,0.8127,0.8127,0.8127,0.9885,0.9885,0.9885,0.9885,0.9885,0.9885,0.6812,0.6812,0.6812,0.6812,0.6812,0.6812,0.527,0.527,0.527,0.527,0.527,0.527,0.7373,0.7373,0.7373,0.7373,0.7373,0.7373,0.6265,0.6265,0.6265,0.6265,0.6265,0.6265,1.0035,1.0035,1.0035,1.0035,1.0035,1.0035,1.099,1.099,1.099,1.099,1.099,1.099,1.3225,1.3225,1.3225,1.3225,1.3225,1.3225,1.2483,1.2483,1.2483,1.2483,1.2483,1.2483,0.8429,0.8429,0.8429,0.8429,0.8429],"m":[-0.614,-0.614,0.292,0.025,-0.325,-1.373,-0.53,0.314,0.314,-1.495,-1.117,-0.55,-0.484,-0.484,-0.417,-0.997,-0.985,-0.959,-1.211,-1.211,-1.463,1.459,0.972,0.242,-0.631,-0.631,-1.504,-1.565,-1.101,-0.404,-0.541,-0.541,-0.677,-0.753,-0.868,-1.039,-0.878,-0.878,-0.716,-0.436,-0.558,-0.74,-0.893,-1.046,-1.046,-1.468,-1.373,-1.229,-1.308,-1.387,-1.387,-0.737,-0.904,-1.404,-1.477,-1.477,-1.55,-1.556,-1.545,-1.528,-1.519,-1.519,-1.509,-1.446,-1.405,-1.344,-1.163,-1.163,-0.982,-1.427,-1.42,-1.409,-1.146,-0.883,-0.883,-0.141,-0.486,-1.004,-1.265,-1.265,-1.526,0.237,-0.03,-0.432,0.487,0.487,1.406,-0.852,-0.792,-0.703,-0.942,-0.942,-1.18,0.414,-0.07,-1.521],"below":100.0,"k":1.0155},
"road/brondehach": {"len":3919.321,"s":[77.5,107.5,212.5,272.5,327.5,367.5,397.5,557.5,617.5,643.8,659.5,685.0,807.5,867.5,927.5,1022.5,1052.5,1202.5,1262.5,1322.5,1872.5,1902.5,1987.5,2047.5,2107.5,2182.5,2212.5,2282.5,2342.5,2402.5,2622.5,2652.5,2688.8,2740.0,2745.0,2748.0,2765.0,2796.2,2842.5,2845.6,2847.5,2863.8,2942.5,3002.5,3062.5,3277.5,3307.5,3387.5,3447.5,3507.5],"f":[1.0,1.1167,1.1167,1.1167,1.1167,1.1167,1.3294,1.3294,1.3294,1.3294,1.3294,1.362,1.362,1.362,1.362,1.362,1.0,1.0,1.0,1.0,1.0,1.1677,1.1677,1.1677,1.1677,1.1677,1.0,1.0,1.0,1.0,1.0,1.1096,1.1096,1.1096,1.1096,1.1096,1.355,1.355,1.355,1.355,1.355,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0],"b":[1.0,1.1631,1.1631,1.1631,1.1631,1.1631,1.0594,1.0594,1.0594,1.0594,1.0594,0.7911,0.7911,0.7911,0.7911,0.7911,1.0,1.0,1.0,1.0,1.0,1.1971,1.1971,1.1971,1.1971,1.1971,1.0,1.0,1.0,1.0,1.0,0.9548,0.9548,0.9548,0.9548,0.9548,0.7455,0.7455,0.7455,0.7455,0.7455,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0],"m":[-0.237,-0.237,-0.474,-0.752,-0.269,-0.525,-0.525,-0.78,0.003,-0.728,-0.147,-0.147,0.435,-0.647,-0.91,-0.455,-0.455,0.0,0.0,0.0,-0.015,-0.015,-0.03,-0.021,-0.898,-0.449,-0.449,0.0,0.0,0.0,-0.22,-0.439,-0.439,-0.35,-0.527,-0.723,-0.918,-0.918,-1.078,0.125,0.062,0.062,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0]},
"road/corkscrew": {"len":3608.45,"s":[212.5,242.5,427.5,487.5,500.5,520.0,539.5,567.5,710.0,770.0,785.0,818.8,852.5,882.5,977.5,1037.5,1052.5,1097.5,1312.5,1342.5,1467.5,1527.5,1542.5,1587.5,1747.5,1777.5,1872.5,1932.5,1947.5,1992.5,2232.5,2262.5,2397.5,2457.5,2459.2,2461.9,2464.5,2471.5,2479.4,2492.5,2501.0,2513.8,2526.5,2550.0,2640.0,2700.0,2715.0,2743.8,2772.5,2802.5,2922.5,2982.5,2997.5,3022.5,3047.5,3077.5,3207.5,3267.5,3282.5,3327.5],"f":[2.0055,1.0826,1.0826,1.0826,1.0649,1.0649,1.0649,1.224,1.224,1.224,1.3992,1.3992,1.3992,1.2647,1.2647,1.2647,1.299,1.299,1.299,1.2946,1.2946,1.2946,1.2359,1.2359,1.2359,1.5484,1.5484,1.5484,1.6657,1.6657,1.6657,0.9721,0.9721,0.9721,1.012,1.012,1.012,1.7329,1.7329,1.7329,1.7025,1.7025,1.7025,1.1911,1.1911,1.1911,1.1655,1.1655,1.1655,1.4944,1.4944,1.4944,1.4045,1.4045,1.4045,1.4418,1.4418,1.4418,2.0055,2.0055],"b":[0.957,1.5318,1.5318,1.5318,1.5318,1.5318,1.5318,0.9607,0.9607,0.9607,0.9607,0.9607,0.9607,0.5115,0.5115,0.5115,0.5115,0.5115,0.5115,0.9492,0.9492,0.9492,0.9492,0.9492,0.9492,1.3534,1.3534,1.3534,1.3534,1.3534,1.3534,0.5737,0.5737,0.5737,0.5737,0.5737,0.5737,1.2834,1.2834,1.2834,1.2834,1.2834,1.2834,0.7836,0.7836,0.7836,0.7836,0.7836,0.7836,0.9457,0.9457,0.9457,0.9457,0.9457,0.9457,0.957,0.957,0.957,0.957,0.957],"m":[-1.14,-1.14,-1.345,-1.512,-1.501,-1.485,-1.521,-1.521,-1.556,-1.254,-1.285,-1.353,-1.409,-1.409,-1.464,-0.534,-0.415,-0.056,-0.804,-0.804,-1.552,-1.531,-1.462,-1.257,-1.289,-1.289,-1.322,-0.072,0.255,1.235,0.077,0.077,-1.082,-0.614,-0.682,-0.784,-0.546,-0.307,-0.307,-1.505,-1.495,-1.481,-0.029,-0.029,1.423,-1.322,-1.044,-0.513,-0.708,-0.708,-0.903,-0.645,-0.467,-0.172,-0.622,-0.622,-1.073,-1.486,-1.348,-0.935],"solo":{"s":[212.5,242.5,427.5,487.5,500.5,520.0,539.5,567.5,710.0,770.0,785.0,818.8,852.5,882.5,977.5,1037.5,1052.5,1097.5,1312.5,1342.5,1467.5,1527.5,1542.5,1587.5,1747.5,1777.5,1872.5,1932.5,1947.5,1992.5,2232.5,2262.5,2397.5,2457.5,2459.2,2461.9,2464.5,2471.5,2479.4,2492.5,2501.0,2513.8,2526.5,2550.0,2640.0,2700.0,2715.0,2743.8,2772.5,2802.5,2922.5,2982.5,2997.5,3022.5,3047.5,3077.5,3207.5,3267.5,3282.5,3327.5],"f":[2.0354,1.1269,1.1269,1.1269,1.105,1.105,1.105,1.2186,1.2186,1.2186,1.4526,1.4526,1.4526,1.2943,1.2943,1.2943,1.2785,1.2785,1.2785,1.3061,1.3061,1.3061,1.2587,1.2587,1.2587,1.5018,1.5018,1.5018,1.6156,1.6156,1.6156,0.9429,0.9429,0.9429,0.9815,0.9815,0.9815,1.6808,1.6808,1.6808,1.6513,1.6513,1.6513,1.2216,1.2216,1.2216,1.161,1.161,1.161,1.6644,1.6644,1.6644,1.2392,1.2392,1.2392,1.4443,1.4443,1.4443,2.0354,2.0354],"b":[0.9573,1.515,1.515,1.515,1.515,1.515,1.515,0.9623,0.9623,0.9623,0.9623,0.9623,0.9623,0.5058,0.5058,0.5058,0.5058,0.5058,0.5058,0.9245,0.9245,0.9245,0.9245,0.9245,0.9245,1.3534,1.3534,1.3534,1.3534,1.3534,1.3534,0.5737,0.5737,0.5737,0.5737,0.5737,0.5737,1.2834,1.2834,1.2834,1.2834,1.2834,1.2834,0.8483,0.8483,0.8483,0.8483,0.8483,0.8483,0.8553,0.8553,0.8553,0.8553,0.8553,0.8553,0.9573,0.9573,0.9573,0.9573,0.9573],"m":[-1.078,-1.078,-1.31,-1.523,-1.528,-1.535,-1.559,-1.559,-1.583,-1.322,-1.371,-1.482,-1.515,-1.515,-1.547,-0.413,-0.369,-0.239,-0.865,-0.865,-1.492,-1.473,-1.367,-1.05,-1.186,-1.186,-1.322,-0.072,0.255,1.235,0.077,0.077,-1.082,-0.614,-0.682,-0.784,-0.546,-0.307,-0.307,-1.505,-1.495,-1.481,-0.002,-0.002,1.477,-1.567,-1.3,-0.789,-0.887,-0.887,-0.985,-0.656,-0.624,-0.573,-0.956,-0.956,-1.339,-1.587,-1.402,-0.845],"k":1.031}},
"road/e-track-1": {"len":3243.644,"s":[67.5,97.5,222.5,282.5,342.5,832.5,862.5,947.5,1007.5,1010.6,1012.5,1028.8,1122.5,1182.5,1215.0,1234.5,1262.5,1392.5,1452.5,1458.8,1462.5,1479.0,1500.0,1535.0,1573.8,1597.5,1627.5,1795.0,1855.0,1915.0,2372.5,2402.5,2552.5,2612.5,2615.6,2617.5,2623.5,2630.6,2642.5,2646.2,2648.5,2657.5,2668.8,2687.5,2690.6,2692.5,2699.0,2706.9,2720.0,2780.0],"f":[1.1233,1.388,1.388,1.388,1.388,1.388,1.5666,1.5666,1.5666,1.5666,1.5666,1.4929,1.4929,1.4929,1.4929,1.4929,1.3288,1.3288,1.3288,1.3288,1.3288,1.3103,1.3103,1.3103,1.3103,1.3103,1.6833,1.6833,1.6833,1.6833,1.6833,1.7671,1.7671,1.7671,1.7671,1.7671,1.0605,1.0605,1.0605,1.0605,1.0605,1.0769,1.0769,1.0769,1.0769,1.0769,1.1233,1.1233,1.1233,1.1233],"b":[1.2051,1.195,1.195,1.195,1.195,1.195,0.9457,0.9457,0.9457,0.9457,0.9457,0.9138,0.9138,0.9138,0.9138,0.9138,1.1683,1.1683,1.1683,1.1683,1.1683,0.9802,0.9802,0.9802,0.9802,0.9802,0.9248,0.9248,0.9248,0.9248,0.9248,1.002,1.002,1.002,1.002,1.002,0.6919,0.6919,0.6919,0.6919,0.6919,0.9865,0.9865,0.9865,0.9865,0.9865,1.2051,1.2051,1.2051,1.2051],"m":[-0.529,-0.529,-0.959,-0.654,-0.338,-0.447,-0.447,-0.557,0.003,0.537,0.456,0.456,0.375,-0.977,-0.894,-0.69,-0.69,-0.485,-0.971,-0.756,-0.772,-0.789,-0.789,-0.559,-1.066,-0.709,-0.709,-0.353,-0.601,-0.713,-0.789,-0.789,-0.865,-1.006,-1.002,-0.45,0.102,0.102,-0.302,-0.326,-0.333,-0.339,-0.339,0.124,-0.882,-0.876,-0.87,-0.87,1.036,-0.1]},
"road/e-track-2": {"len":5380.548,"s":[562.5,592.5,777.5,837.5,846.0,858.8,871.5,892.5,911.2,942.5,944.8,948.1,951.5,968.8,994.4,1035.0,1050.0,1095.0,1257.5,1287.5,1465.0,1525.0,1532.0,1542.5,1553.0,1575.0,1603.8,1647.5,1649.8,1653.1,1656.5,1673.8,1698.1,1737.5,1740.8,1745.6,1750.5,1768.8,1862.5,1922.5,1928.0,1936.2,1944.5,1965.0,2032.5,2092.5,2107.5,2140.0,2172.5,2202.5,2340.0,2400.0,2402.5,2406.2,2410.0,2425.5,2445.0,2477.5,2492.5,2537.5,2662.5,2692.5,2852.5,2912.5,2914.8,2918.1,2921.5,2938.8,2975.6,3027.5,3035.0,3046.2,3057.5,3075.5,3091.2,3117.5,3132.5,3177.5,3672.5,3702.5,3731.2,3775.0,3790.0,3835.0,3927.5,3957.5,4102.5,4162.5,4163.8,4165.6,4167.5,4176.5,4188.1,4207.5,4222.5,4267.5,4393.5,4411.5,4425.0,4447.5,4462.5,4507.5,4632.5,4662.5,4710.0,4770.0,4785.0,4811.2,4837.5,4867.5,4982.5,5042.5,5046.0,5051.2,5056.5,5072.5,5091.2,5122.5,5137.5,5182.5],"f":[1.0985,1.0557,1.0557,1.0557,1.4266,1.4266,1.4266,1.0914,1.0914,1.0914,1.0934,1.0934,1.0934,1.2413,1.2413,1.2413,1.3054,1.3054,1.3054,1.3996,1.3996,1.3996,1.5255,1.5255,1.5255,1.2864,1.2864,1.2864,1.3139,1.3139,1.3139,1.6256,1.6256,1.6256,1.6641,1.6641,1.6641,1.0574,1.0574,1.0574,1.1627,1.1627,1.1627,1.2671,1.2671,1.2671,1.3176,1.3176,1.3176,1.4309,1.4309,1.4309,1.6487,1.6487,1.6487,1.4295,1.4295,1.4295,1.491,1.491,1.491,1.1696,1.1696,1.1696,1.145,1.145,1.145,1.386,1.386,1.386,1.3956,1.3956,1.3956,1.1305,1.1305,1.1305,1.1886,1.1886,1.1886,1.2714,1.2714,1.2714,1.2086,1.2086,1.2086,1.3653,1.3653,1.3653,1.3938,1.3938,1.3938,1.1766,1.1766,1.1766,1.1839,1.1839,1.1839,1.2679,1.2679,1.2679,1.2707,1.2707,1.2707,1.0886,1.0886,1.0886,1.0033,1.0033,1.0033,1.4487,1.4487,1.4487,1.412,1.412,1.412,1.2583,1.2583,1.2583,1.0985,1.0985],"b":[0.7937,1.1014,1.1014,1.1014,1.1014,1.1014,1.1014,0.7183,0.7183,0.7183,0.7183,0.7183,0.7183,0.937,0.937,0.937,0.937,0.937,0.937,0.8982,0.8982,0.8982,0.8982,0.8982,0.8982,0.5759,0.5759,0.5759,0.5759,0.5759,0.5759,1.312,1.312,1.312,1.312,1.312,1.312,0.602,0.602,0.602,0.602,0.602,0.602,0.9584,0.9584,0.9584,0.9584,0.9584,0.9584,0.8757,0.8757,0.8757,0.8757,0.8757,0.8757,0.7391,0.7391,0.7391,0.7391,0.7391,0.7391,0.9082,0.9082,0.9082,0.9082,0.9082,0.9082,0.6801,0.6801,0.6801,0.6801,0.6801,0.6801,1.2021,1.2021,1.2021,1.2021,1.2021,1.2021,0.9273,0.9273,0.9273,0.9273,0.9273,0.9273,0.8885,0.8885,0.8885,0.8885,0.8885,0.8885,0.7354,0.7354,0.7354,0.7354,0.7354,0.7354,1.0443,1.0443,1.0443,1.0443,1.0443,1.0443,1.1037,1.1037,1.1037,1.1037,1.1037,1.1037,0.8762,0.8762,0.8762,0.8762,0.8762,0.8762,0.7937,0.7937,0.7937,0.7937,0.7937],"m":[-0.753,-0.753,-1.495,0.283,0.136,-0.085,0.33,0.745,0.745,-1.418,-1.424,-1.433,-0.918,-0.404,-0.404,-0.858,-0.614,0.119,-0.519,-0.519,-1.157,-1.586,-1.391,-1.098,-1.222,-1.346,-1.346,-1.421,-1.278,-1.063,-1.209,-1.355,-1.355,-0.511,-0.739,-1.08,-0.389,-0.389,0.302,-1.564,-1.062,-0.309,-0.614,-0.614,-0.92,-0.234,-0.265,-0.332,-0.694,-0.694,-1.056,-1.509,-1.404,-1.247,-1.047,-0.848,-0.848,-0.391,-0.293,0.001,-0.167,-0.167,-0.334,-1.489,-1.315,-1.056,-1.248,-1.441,-1.441,-0.681,-0.498,-0.223,-0.667,-1.112,-1.112,-1.184,-0.976,-0.352,-0.921,-1.49,-1.49,-0.19,-0.307,-0.66,-0.725,-0.725,-0.791,-1.076,-1.244,-1.496,-1.335,-1.175,-1.175,-0.503,-0.618,-0.964,-0.865,-0.766,-0.766,-0.526,-0.715,-1.283,-0.425,-0.425,0.434,-0.311,-0.297,-0.272,-0.75,-0.75,-1.228,-0.977,-1.173,-1.467,-1.493,-1.519,-1.519,1.057,0.79,-0.011],"below":100.0,"k":1.031},
"road/e-track-3": {"len":4208.356,"s":[207.5,237.5,362.5,422.5,428.8,432.5,445.5,461.2,487.5,547.5,627.5,657.5,800.0,860.0,897.5,920.5,949.5,971.2,1007.5,1067.5,1137.5,1167.5,1272.5,1332.5,1334.4,1335.5,1344.0,1355.6,1375.0,1435.0,2287.5,2317.5,2665.0,2725.0,2735.0,2741.0,2760.0,2782.5,2820.0,2880.0,2955.0,2985.0,3026.2,3082.5,3142.5,3217.5,3247.5,3412.5,3472.5,3497.5,3512.5,3537.5,3582.5,3642.5,3658.8,3668.5,3690.0,3782.5,3842.5,3848.8,3852.5,3866.5,3883.8,3912.5,3972.5],"f":[1.395,1.7061,1.7061,1.7061,1.7061,1.7061,1.1073,1.1073,1.1073,1.1073,1.1073,0.9745,0.9745,0.9745,0.9745,0.9745,1.1103,1.1103,1.1103,1.1103,1.1103,1.2308,1.2308,1.2308,1.2308,1.2308,1.451,1.451,1.451,1.451,1.451,1.2071,1.2071,1.2071,1.2071,1.2071,1.2593,1.2593,1.2593,1.2593,1.2593,1.2103,1.2103,1.2103,1.2103,1.2103,1.3224,1.3224,1.3224,1.3224,1.3224,1.3903,1.3903,1.3903,1.3903,1.3903,1.4198,1.4198,1.4198,1.4198,1.4198,1.395,1.395,1.395,1.395],"b":[1.1445,0.8928,0.8928,0.8928,0.8928,0.8928,1.006,1.006,1.006,1.006,1.006,0.9305,0.9305,0.9305,0.9305,0.9305,0.825,0.825,0.825,0.825,0.825,1.1055,1.1055,1.1055,1.1055,1.1055,0.8498,0.8498,0.8498,0.8498,0.8498,0.8478,0.8478,0.8478,0.8478,0.8478,0.6368,0.6368,0.6368,0.6368,0.6368,1.054,1.054,1.054,1.054,1.054,0.8885,0.8885,0.8885,0.8885,0.8885,1.296,1.296,1.296,1.296,1.296,0.86,0.86,0.86,0.86,0.86,1.1445,1.1445,1.1445,1.1445],"m":[-0.662,-0.662,-1.033,-1.044,-1.057,-0.965,-0.873,-0.873,-0.133,0.612,0.587,0.587,0.562,-1.074,-1.042,-0.89,-0.738,-0.738,-0.455,-0.456,-0.584,-0.584,-0.713,-0.888,-1.016,-1.02,-1.024,-1.024,-1.008,-0.628,-0.016,-0.016,0.596,-1.03,0.017,0.337,0.657,0.657,-0.539,-0.902,-0.701,-0.5,-0.5,-0.812,-0.84,-0.939,-0.939,-1.037,-1.064,-0.908,-0.835,-0.835,-0.761,-1.041,-0.949,-0.97,-0.97,-0.991,-0.852,-1.037,-0.756,-0.475,-0.475,-0.542,-0.292],"solo":{"s":[207.5,237.5,362.5,422.5,425.0,428.8,432.5,445.5,461.2,487.5,502.5,547.5,627.5,657.5,800.0,860.0,875.0,897.5,920.5,949.5,971.2,1007.5,1022.5,1067.5,1137.5,1167.5,1272.5,1332.5,1333.2,1334.4,1335.5,1344.0,1355.6,1375.0,1390.0,1435.0,2287.5,2317.5,2665.0,2725.0,2729.0,2735.0,2741.0,2760.0,2782.5,2820.0,2835.0,2880.0,2955.0,2985.0,3026.2,3082.5,3097.5,3142.5,3217.5,3247.5,3412.5,3472.5,3497.5,3512.5,3537.5,3582.5,3642.5,3658.8,3668.5,3690.0,3782.5,3842.5,3845.0,3848.8,3852.5,3866.5,3883.8,3912.5,3927.5,3972.5],"f":[1.5008,1.7276,1.7276,1.7276,1.7449,1.7449,1.7449,1.243,1.243,1.243,1.2623,1.2623,1.2623,1.0244,1.0244,1.0244,0.9221,0.9221,0.9221,1.165,1.165,1.165,1.2855,1.2855,1.2855,1.3148,1.3148,1.3148,1.2305,1.2305,1.2305,1.3827,1.3827,1.3827,1.5005,1.5005,1.5005,1.1816,1.1816,1.1816,1.1254,1.1254,1.1254,1.2665,1.2665,1.2665,1.3408,1.3408,1.3408,1.1742,1.1742,1.1742,1.1367,1.1367,1.1367,1.2695,1.2695,1.2695,1.2695,1.2695,1.3347,1.3347,1.3347,1.3347,1.3347,1.4876,1.4876,1.4876,1.4753,1.4753,1.4753,1.4011,1.4011,1.4011,1.5008,1.5008],"b":[1.0643,0.9107,0.9107,0.9107,0.9107,0.9107,0.9107,0.6985,0.6985,0.6985,0.6985,0.6985,0.6985,0.8286,0.8286,0.8286,0.8286,0.8286,0.8286,0.6175,0.6175,0.6175,0.6175,0.6175,0.6175,1.0266,1.0266,1.0266,1.0266,1.0266,1.0266,0.6734,0.6734,0.6734,0.6734,0.6734,0.6734,0.9047,0.9047,0.9047,0.9047,0.9047,0.9047,0.7185,0.7185,0.7185,0.7185,0.7185,0.7185,1.0133,1.0133,1.0133,1.0133,1.0133,1.0133,0.8885,0.8885,0.8885,0.8885,0.8885,1.296,1.296,1.296,1.296,1.296,0.895,0.895,0.895,0.895,0.895,0.895,1.0643,1.0643,1.0643,1.0643,1.0643],"m":[-0.949,-0.949,-1.551,-1.555,-1.561,-1.569,-1.566,-1.563,-1.563,0.243,0.533,1.403,0.96,0.96,0.518,-1.592,-1.59,-1.586,-1.345,-1.103,-1.103,-0.624,-0.223,0.979,-0.266,-0.266,-1.512,-0.897,-1.09,-1.378,-1.4,-1.423,-1.423,-0.969,-1.015,-1.154,-0.15,-0.15,0.854,-1.545,-1.162,-0.588,0.163,0.914,0.914,-0.727,-0.682,-0.548,-0.121,0.307,0.307,-0.872,-0.862,-0.833,-0.935,-0.935,-1.037,-1.064,-0.908,-0.835,-0.835,-0.761,-1.041,-0.949,-1.241,-1.241,-1.532,-0.881,-1.067,-1.347,-0.875,-0.403,-0.403,0.204,0.066,-0.347]}},
"road/e-track-4": {"len":7041.68,"s":[447.5,477.5,637.5,697.5,701.5,707.5,713.5,732.5,760.0,802.5,817.5,862.5,952.5,982.5,1037.5,1097.5,1112.5,1157.5,1357.5,1387.5,1412.5,1452.5,1467.5,1512.5,1572.5,1602.5,1677.5,1737.5,1748.5,1765.0,1781.5,1807.5,1838.8,1885.0,1900.0,1945.0,4347.5,4377.5,4492.5,4552.5,4567.5,4612.5,4792.5,4822.5,4857.5,4907.5,4908.2,4909.4,4910.5,4923.5,4941.9,4972.5,4987.5,5032.5,6017.5,6047.5,6127.5,6187.5,6202.5,6247.5,6437.5,6467.5,6497.5,6542.5,6557.5,6602.5],"f":[1.3706,1.3278,1.3278,1.3278,1.4184,1.4184,1.4184,1.0289,1.0289,1.0289,0.9789,0.9789,0.9789,1.0914,1.0914,1.0914,1.1628,1.1628,1.1628,1.2843,1.2843,1.2843,1.241,1.241,1.241,1.0742,1.0742,1.0742,1.1133,1.1133,1.1133,1.3557,1.3557,1.3557,1.2874,1.2874,1.2874,1.1301,1.1301,1.1301,1.1887,1.1887,1.1887,0.9695,0.9695,0.9695,0.9073,0.9073,0.9073,1.1094,1.1094,1.1094,1.1613,1.1613,1.1613,1.6926,1.6926,1.6926,1.7267,1.7267,1.7267,1.3911,1.3911,1.3911,1.3706,1.3706],"b":[0.8836,1.5318,1.5318,1.5318,1.5318,1.5318,1.5318,0.9845,0.9845,0.9845,0.9845,0.9845,0.9845,0.8559,0.8559,0.8559,0.8559,0.8559,0.8559,1.0703,1.0703,1.0703,1.0703,1.0703,1.0703,0.9955,0.9955,0.9955,0.9955,0.9955,0.9955,0.9876,0.9876,0.9876,0.9876,0.9876,0.9876,1.2406,1.2406,1.2406,1.2406,1.2406,1.2406,0.8787,0.8787,0.8787,0.8787,0.8787,0.8787,0.9357,0.9357,0.9357,0.9357,0.9357,0.9357,1.1344,1.1344,1.1344,1.1344,1.1344,1.1344,0.8836,0.8836,0.8836,0.8836,0.8836],"m":[0.709,0.709,-0.075,-1.546,-1.427,-1.248,-0.542,0.164,0.164,-0.618,-0.534,-0.281,-0.571,-0.571,-0.861,-0.14,-0.329,-0.897,-0.344,0.208,0.208,0.14,-0.234,-1.359,-0.374,-0.374,0.612,-1.553,-1.416,-1.209,-0.501,0.208,0.208,-0.344,0.001,1.035,-0.269,-0.269,-1.573,-0.966,-0.572,0.611,0.204,-0.203,-0.203,-0.171,-0.443,-0.85,-0.559,-0.269,-0.269,-0.216,-0.108,0.218,-0.247,-0.247,-0.712,0.171,-0.085,-0.854,-0.761,-0.668,-0.668,1.489,1.49,1.492],"k":1.031},
"road/e-track-6": {"len":4441.279,"s":[252.5,282.5,382.5,442.5,445.2,449.4,453.5,471.2,509.4,562.5,571.5,585.0,598.5,622.5,762.5,822.5,837.5,882.5,1352.5,1382.5,1512.5,1572.5,1583.0,1598.8,1614.5,1640.0,1677.5,1730.0,1734.0,1740.0,1746.0,1760.0,1775.0,1800.0,1815.0,1860.0,2532.5,2562.5,2705.0,2765.0,2780.0,2825.0,3021.5,3043.5,3060.0,3087.5,3102.5,3147.5,3512.5,3542.5,3735.0,3795.0,3799.0,3805.0,3811.0,3825.5,3841.2,3867.5,3870.5,3875.0,3879.5,3892.5,3907.5,3932.5,3934.0,3936.2,3938.5,3946.5,3956.2,3972.5,3987.5,4032.5],"f":[1.3019,1.4978,1.4978,1.4978,1.4749,1.4749,1.4749,1.6261,1.6261,1.6261,1.579,1.579,1.579,1.314,1.314,1.314,1.3313,1.3313,1.3313,1.5443,1.5443,1.5443,1.5716,1.5716,1.5716,1.2106,1.2106,1.2106,1.2854,1.2854,1.2854,1.2416,1.2416,1.2416,1.31,1.31,1.31,1.5206,1.5206,1.5206,1.7057,1.7057,1.7057,1.2696,1.2696,1.2696,1.2733,1.2733,1.2733,1.3382,1.3382,1.3382,1.3279,1.3279,1.3279,1.108,1.108,1.108,1.0662,1.0662,1.0662,1.2538,1.2538,1.2538,1.2605,1.2605,1.2605,1.1672,1.1672,1.1672,1.3019,1.3019],"b":[1.0494,0.8162,0.8162,0.8162,0.8162,0.8162,0.8162,1.3108,1.3108,1.3108,1.3108,1.3108,1.3108,0.827,0.827,0.827,0.827,0.827,0.827,0.931,0.931,0.931,0.931,0.931,0.931,1.1664,1.1664,1.1664,1.1664,1.1664,1.1664,0.8427,0.8427,0.8427,0.8427,0.8427,0.8427,0.9775,0.9775,0.9775,0.9775,0.9775,0.9775,0.7688,0.7688,0.7688,0.7688,0.7688,0.7688,0.8504,0.8504,0.8504,0.8504,0.8504,0.8504,1.1134,1.1134,1.1134,1.1134,1.1134,1.1134,0.9887,0.9887,0.9887,0.9887,0.9887,0.9887,1.0494,1.0494,1.0494,1.0494,1.0494],"m":[-0.329,-0.329,-1.498,-0.965,-0.98,-1.001,-0.894,-0.787,-0.787,-0.135,-0.378,-0.741,-1.118,-1.118,-1.494,-0.777,-0.911,-1.315,-1.401,-1.401,-1.486,-1.535,-0.593,0.82,-0.352,-1.525,-1.525,-1.171,-0.953,-0.626,0.128,0.883,0.883,-1.375,-0.873,0.633,-0.435,-0.435,-1.502,-1.384,-1.323,-1.141,-0.908,-0.675,-0.675,-0.869,-0.609,0.174,-0.486,-0.486,-1.145,-0.684,-0.684,-0.683,-0.508,-0.333,-0.333,-1.154,-0.777,-0.213,-0.427,-0.641,-0.641,-0.741,-0.666,-0.552,-0.376,-0.2,-0.2,-1.49,-0.907,0.841],"below":100.0,"k":1.031},
"road/forza": {"len":5784.107,"s":[2192.5,2222.5,2350.0,2410.0,2470.0,2527.5,2557.5,2672.5,2732.5,2792.5,3637.5,3667.5,3767.5,3827.5,3831.9,3834.5,3851.0,3873.1,3910.0,3916.2,3920.0,3931.5,3945.0,3967.5,4027.5,4847.5,4877.5,4987.5,5047.5,5107.5],"f":[1.0301,1.1245,1.1245,1.1245,1.1245,1.1245,1.3131,1.3131,1.3131,1.3131,1.3131,1.569,1.569,1.569,1.569,1.569,1.3992,1.3992,1.3992,1.3992,1.3992,1.037,1.037,1.037,1.037,1.037,1.0301,1.0301,1.0301,1.0301],"b":[1.4144,0.9762,0.9762,0.9762,0.9762,0.9762,0.8881,0.8881,0.8881,0.8881,0.8881,1.1832,1.1832,1.1832,1.1832,1.1832,1.0397,1.0397,1.0397,1.0397,1.0397,1.3078,1.3078,1.3078,1.3078,1.3078,1.4144,1.4144,1.4144,1.4144],"m":[-0.527,-0.527,-1.074,-1.075,-0.942,-0.992,-0.992,-1.043,-0.695,-0.983,-0.992,-0.992,-1.002,0.325,-0.023,0.051,0.126,0.126,-0.528,-0.408,-0.695,-0.983,-0.983,-0.67,-0.509,-0.71,-0.71,-0.911,-0.747,0.021],"solo":{"s":[2192.5,2222.5,2350.0,2410.0,2470.0,2527.5,2557.5,2672.5,2732.5,2747.5,2792.5,3637.5,3667.5,3767.5,3827.5,3829.2,3831.9,3834.5,3851.0,3873.1,3910.0,3912.5,3916.2,3920.0,3931.5,3945.0,3967.5,3982.5,4027.5,4847.5,4877.5,4987.5,5047.5,5062.5,5107.5],"f":[1.0183,1.0907,1.0907,1.0907,1.0907,1.0907,1.2575,1.2575,1.2575,1.3703,1.3703,1.3703,1.5906,1.5906,1.5906,1.7302,1.7302,1.7302,1.2757,1.2757,1.2757,1.2201,1.2201,1.2201,0.9563,0.9563,0.9563,1.0332,1.0332,1.0332,1.0674,1.0674,1.0674,1.0183,1.0183],"b":[1.4131,0.9762,0.9762,0.9762,0.9762,0.9762,0.8186,0.8186,0.8186,0.8186,0.8186,0.8186,1.5384,1.5384,1.5384,1.5384,1.5384,1.5384,1.2687,1.2687,1.2687,1.2687,1.2687,1.2687,1.1934,1.1934,1.1934,1.1934,1.1934,1.1934,1.4131,1.4131,1.4131,1.4131,1.4131],"m":[-0.428,-0.428,-1.074,-1.075,-0.942,-1.224,-1.224,-1.507,-0.685,-0.853,-1.36,-1.432,-1.432,-1.504,-0.54,-0.705,-0.953,0.219,1.391,1.391,-0.436,-0.462,-0.501,-0.907,-1.314,-1.314,-0.633,-0.61,-0.542,-0.673,-0.673,-0.804,-0.766,-0.52,0.219],"k":1.031,"below":100.0}},
"road/g-track-1": {"len":2057.557,"s":[282.5,312.5,430.0,490.0,505.0,550.0,747.5,777.5,910.0,970.0,979.0,992.5,1006.0,1030.0,1095.0,1155.0,1166.5,1183.8,1201.0,1227.5,1250.0,1287.5,1302.5,1347.5,1727.5,1757.5,1897.5,1957.5,1972.5,2017.5],"f":[1.1987,1.6555,1.6555,1.6555,1.6449,1.6449,1.6449,1.0922,1.0922,1.0922,1.0541,1.0541,1.0541,1.3514,1.3514,1.3514,1.396,1.396,1.396,1.0595,1.0595,1.0595,1.0232,1.0232,1.0232,1.1663,1.1663,1.1663,1.1987,1.1987],"b":[1.5462,1.3716,1.3716,1.3716,1.3716,1.3716,1.3716,1.2056,1.2056,1.2056,1.2056,1.2056,1.2056,0.5744,0.5744,0.5744,0.5744,0.5744,0.5744,0.9591,0.9591,0.9591,0.9591,0.9591,0.9591,1.5462,1.5462,1.5462,1.5462,1.5462],"m":[-0.03,-0.03,1.431,-0.017,-0.096,-0.334,-0.319,-0.319,-0.304,-0.457,-0.866,-1.48,-1.505,-1.505,-1.529,-1.467,-0.543,0.842,0.389,-0.063,-0.063,-0.298,-0.326,-0.412,0.428,0.428,1.269,0.194,-0.227,-1.49],"below":100.0,"k":1.031},
"road/g-track-2": {"len":3185.827,"s":[527.5,557.5,692.5,752.5,762.0,776.2,790.5,815.0,867.5,927.5,942.5,987.5,1322.5,1352.5,1422.5,1482.5,1483.2,1484.4,1485.5,1497.5,1514.4,1542.5,1557.5,1602.5,2217.5,2247.5,2297.5,2357.5,2372.5,2417.5,2507.5,2537.5,2667.5,2727.5,2742.5,2787.5],"f":[1.1372,1.1861,1.1861,1.1861,1.1746,1.1746,1.1746,1.18,1.18,1.18,1.1859,1.1859,1.1859,1.1564,1.1564,1.1564,1.2,1.2,1.2,1.4127,1.4127,1.4127,1.5366,1.5366,1.5366,1.238,1.238,1.238,1.3666,1.3666,1.3666,1.1959,1.1959,1.1959,1.1372,1.1372],"b":[1.4787,1.5494,1.5494,1.5494,1.5494,1.5494,1.5494,1.0473,1.0473,1.0473,1.0473,1.0473,1.0473,0.9968,0.9968,0.9968,0.9968,0.9968,0.9968,0.7446,0.7446,0.7446,0.7446,0.7446,0.7446,0.9991,0.9991,0.9991,0.9991,0.9991,0.9991,1.4787,1.4787,1.4787,1.4787,1.4787],"m":[0.721,0.721,1.477,-1.253,-0.728,0.061,-0.278,-0.278,-0.616,-0.283,-0.304,-0.367,-0.76,-0.76,-1.152,-0.131,-0.27,-0.478,-0.472,-0.467,-0.467,-0.331,-0.506,-1.029,0.219,0.219,1.467,0.418,0.308,-0.022,0.63,0.63,1.282,-1.579,-1.193,-0.035],"below":100.0,"k":1.031},
"road/g-track-3": {"len":2843.093,"s":[52.5,61.6,65.1,83.8,192.5,252.5,311.2,355.0,385.0,416.2,462.5,477.5,486.5,507.5,617.5,677.5,688.8,695.5,715.0,780.0,840.0,900.0,1102.5,1132.5,1272.5,1332.5,1392.5,1505.0,1535.0,1617.5,1677.5,1692.5,1701.5,1722.5,1867.5,1927.5,1987.5,2057.5,2087.5,2172.5,2232.5,2238.1,2241.5,2258.8,2377.5,2437.5,2497.5,2742.5,2772.5,2835.6],"f":[1.2235,1.2235,1.2235,1.3945,1.3945,1.3945,1.3945,1.3945,1.6978,1.6978,1.6978,1.6978,1.6978,1.3496,1.3496,1.3496,1.3496,1.3496,1.3828,1.3828,1.3828,1.3828,1.3828,1.3768,1.3768,1.3768,1.3768,1.3768,1.2142,1.2142,1.2142,1.2142,1.2142,1.1134,1.1134,1.1134,1.1134,1.1134,1.0872,1.0872,1.0872,1.0872,1.0872,1.1561,1.1561,1.1561,1.1561,1.1561,1.2235,1.2235],"b":[1.0089,1.0089,1.0089,1.0512,1.0512,1.0512,1.0512,1.0512,0.9382,0.9382,0.9382,0.9382,0.9382,1.2337,1.2337,1.2337,1.2337,1.2337,1.393,1.393,1.393,1.393,1.393,1.2885,1.2885,1.2885,1.2885,1.2885,0.9972,0.9972,0.9972,0.9972,0.9972,1.1102,1.1102,1.1102,1.1102,1.1102,0.9809,0.9809,0.9809,0.9809,0.9809,1.2478,1.2478,1.2478,1.2478,1.2478,1.0089,1.0089],"m":[-0.13,-0.869,-0.968,-0.968,-1.068,-1.056,-1.075,-0.629,-0.183,-0.183,-0.035,-0.786,-0.818,-0.818,-0.849,-0.962,-0.645,-0.525,-0.525,-0.405,-0.279,-0.425,0.534,0.534,1.493,0.205,-1.042,-0.301,-0.301,0.44,-0.165,-0.399,-0.164,-0.164,0.07,-0.54,0.068,-0.138,-0.138,-0.343,0.162,-0.266,0.218,0.218,0.702,-0.471,-0.47,-0.73,-0.73,-0.989]},
"road/ole-road-1": {"len":6282.798,"s":[357.5,387.5,515.0,575.0,579.0,585.0,591.0,610.0,715.0,775.0,790.0,835.0,2387.5,2417.5,2502.5,2562.5,2574.5,2592.5,2610.5,2637.5,2762.5,2822.5,2837.5,2882.5,3037.5,3067.5,3102.5,3152.5,3167.5,3200.0,3232.5,3262.5,3347.5,3407.5,3410.2,3414.4,3418.5,3436.2,3469.4,3517.5,3520.5,3525.0,3529.5,3547.5,3597.5,3657.5,3717.5,3922.5,3952.5,4067.5,4127.5,4187.5,4602.5,4632.5,4762.5,4822.5,4826.0,4831.2,4836.5,4855.0,4878.8,4917.5,4935.0,4945.5,4967.5,4992.5,5032.5,5092.5],"f":[1.0,1.5046,1.5046,1.5046,1.6539,1.6539,1.6539,1.2225,1.2225,1.2225,1.1791,1.1791,1.1791,1.1589,1.1589,1.1589,1.1929,1.1929,1.1929,1.5777,1.5777,1.5777,1.7573,1.7573,1.7573,1.6799,1.6799,1.6799,1.6654,1.6654,1.6654,1.1025,1.1025,1.1025,1.0652,1.0652,1.0652,1.27,1.27,1.27,1.2455,1.2455,1.2455,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.4374,1.4374,1.4374,1.4858,1.4858,1.4858,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0],"b":[1.0,1.1256,1.1256,1.1256,1.1256,1.1256,1.1256,1.2711,1.2711,1.2711,1.2711,1.2711,1.2711,1.2274,1.2274,1.2274,1.2274,1.2274,1.2274,1.0361,1.0361,1.0361,1.0361,1.0361,1.0361,1.3099,1.3099,1.3099,1.3099,1.3099,1.3099,0.9002,0.9002,0.9002,0.9002,0.9002,0.9002,0.7725,0.7725,0.7725,0.7725,0.7725,0.7725,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0295,1.0295,1.0295,1.0295,1.0295,1.0295,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0],"m":[-0.062,-0.062,-0.125,0.141,0.221,0.34,0.194,0.194,0.047,-0.283,0.03,0.97,0.82,0.82,0.67,0.973,1.138,1.385,-0.081,-0.081,-1.548,-0.365,-0.59,-1.266,0.056,1.378,1.378,-0.98,-0.265,1.285,1.261,1.261,1.237,-1.072,-1.063,-1.048,-1.103,-1.158,-1.158,0.844,-0.012,-1.296,-0.648,-0.648,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,-0.367,-0.367,-0.733,-0.177,-0.274,-0.419,-0.21,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0],"k":1.0155,"solo":{"s":[357.5,387.5,515.0,575.0,579.0,585.0,591.0,610.0,715.0,775.0,790.0,835.0,2387.5,2417.5,2502.5,2562.5,2574.5,2592.5,2610.5,2637.5,2762.5,2822.5,2837.5,2882.5,3037.5,3067.5,3102.5,3152.5,3167.5,3200.0,3232.5,3262.5,3347.5,3407.5,3410.2,3414.4,3418.5,3436.2,3469.4,3517.5,3520.5,3525.0,3529.5,3547.5,3597.5,3657.5,3672.5,3717.5,3922.5,3952.5,4067.5,4127.5,4142.5,4187.5,4602.5,4632.5,4762.5,4822.5,4826.0,4831.2,4836.5,4855.0,4878.8,4917.5,4924.5,4935.0,4945.5,4967.5,4992.5,5032.5,5047.5,5092.5],"f":[1.1074,1.4868,1.4868,1.4868,1.4612,1.4612,1.4612,1.2602,1.2602,1.2602,1.3869,1.3869,1.3869,1.1266,1.1266,1.1266,1.3076,1.3076,1.3076,1.5942,1.5942,1.5942,1.702,1.702,1.702,1.7556,1.7556,1.7556,1.8622,1.8622,1.8622,1.1524,1.1524,1.1524,1.4357,1.4357,1.4357,1.0895,1.0895,1.0895,1.3648,1.3648,1.3648,1.7489,1.7489,1.7489,2.1056,2.1056,2.1056,1.1698,1.1698,1.1698,1.3093,1.3093,1.3093,1.5513,1.5513,1.5513,1.4707,1.4707,1.4707,1.4472,1.4472,1.4472,1.643,1.643,1.643,0.976,0.976,0.976,1.1074,1.1074],"b":[0.6018,1.1848,1.1848,1.1848,1.1848,1.1848,1.1848,1.0225,1.0225,1.0225,1.0225,1.0225,1.0225,1.1575,1.1575,1.1575,1.1575,1.1575,1.1575,1.0167,1.0167,1.0167,1.0167,1.0167,1.0167,1.199,1.199,1.199,1.199,1.199,1.199,0.5918,0.5918,0.5918,0.5918,0.5918,0.5918,1.4232,1.4232,1.4232,1.4232,1.4232,1.4232,0.6286,0.6286,0.6286,0.6286,0.6286,0.6286,0.8647,0.8647,0.8647,0.8647,0.8647,0.8647,0.9033,0.9033,0.9033,0.9033,0.9033,0.9033,1.122,1.122,1.122,1.122,1.122,1.122,0.6018,0.6018,0.6018,0.6018,0.6018],"m":[0.084,0.084,-0.075,-0.211,-0.211,-0.209,0.403,0.403,1.015,-1.009,-0.435,1.288,1.057,1.057,0.826,1.426,1.445,1.474,-0.055,-0.055,-1.585,-0.595,-0.831,-1.54,-0.024,1.492,1.492,-1.05,-0.259,1.454,1.455,1.455,1.455,-1.112,-1.05,-0.957,-1.223,-1.489,-1.489,1.285,0.165,-1.515,-1.513,-1.513,-1.511,-0.08,-0.274,-0.857,0.264,0.264,1.385,0.121,-0.262,-1.412,-1.487,-1.487,-1.563,-0.589,-0.682,-0.82,-1.208,-1.596,-1.596,0.367,0.212,-0.02,-0.117,-0.214,-0.214,-0.215,-0.1,0.242],"below":100.0}},
"road/ruudskogen": {"len":3274.203,"s":[82.5,112.5,275.0,335.0,343.0,355.0,367.0,390.0,432.5,490.0,505.0,550.0,922.5,952.5,1032.5,1092.5,1152.5,1322.5,1352.5,1462.5,1522.5,1537.5,1582.5,1707.5,1737.5,1855.0,1915.0,1919.0,1925.0,1931.0,1950.0,1992.5,2050.0,2065.0,2110.0,2517.5,2547.5,2590.0,2647.5,2662.5,2707.5,2862.5,2892.5,2942.5,3002.5,3017.5,3062.5],"f":[1.0784,1.3601,1.3601,1.3601,1.1323,1.1323,1.1323,1.4039,1.4039,1.4039,1.2518,1.2518,1.2518,1.0,1.0,1.0,1.0,1.0,1.3717,1.3717,1.3717,1.3578,1.3578,1.3578,1.3105,1.3105,1.3105,1.5315,1.5315,1.5315,1.0653,1.0653,1.0653,1.4102,1.4102,1.4102,1.5143,1.5143,1.5143,1.5419,1.5419,1.5419,1.0677,1.0677,1.0677,1.0784,1.0784],"b":[0.8881,1.5785,1.5785,1.5785,1.5785,1.5785,1.5785,0.874,0.874,0.874,0.874,0.874,0.874,1.0,1.0,1.0,1.0,1.0,0.7557,0.7557,0.7557,0.7557,0.7557,0.7557,0.7264,0.7264,0.7264,0.7264,0.7264,0.7264,0.6938,0.6938,0.6938,0.6938,0.6938,0.6938,1.2157,1.2157,1.2157,1.2157,1.2157,1.2157,0.8881,0.8881,0.8881,0.8881,0.8881],"m":[-0.328,-0.328,-0.387,1.38,1.366,1.346,1.3,1.254,1.254,-0.553,-0.804,-1.559,-0.779,-0.779,0.0,0.0,0.0,-0.246,-0.246,-0.491,0.137,0.012,-0.362,-0.753,-0.753,-1.144,-1.256,-1.358,-1.512,-0.181,1.15,1.15,-1.517,-0.768,1.478,0.318,-0.842,-0.842,0.933,1.067,1.467,0.453,0.453,-0.561,-0.613,-0.527,-0.268],"k":1.031,"solo":{"s":[82.5,112.5,275.0,335.0,343.0,355.0,367.0,390.0,432.5,490.0,505.0,550.0,922.5,952.5,1032.5,1092.5,1107.5,1152.5,1322.5,1352.5,1462.5,1522.5,1537.5,1582.5,1707.5,1737.5,1855.0,1915.0,1919.0,1925.0,1931.0,1950.0,1992.5,2050.0,2065.0,2110.0,2517.5,2547.5,2590.0,2647.5,2662.5,2707.5,2862.5,2892.5,2942.5,3002.5,3017.5,3062.5],"f":[1.0948,1.3809,1.3809,1.3809,1.1496,1.1496,1.1496,1.4127,1.4127,1.4127,1.36,1.36,1.36,1.2742,1.2742,1.2742,1.2416,1.2416,1.2416,1.4058,1.4058,1.4058,1.4266,1.4266,1.4266,1.2854,1.2854,1.2854,1.2437,1.2437,1.2437,1.3084,1.3084,1.3084,1.2203,1.2203,1.2203,1.5535,1.5535,1.5535,1.6337,1.6337,1.6337,1.084,1.084,1.084,1.0948,1.0948],"b":[0.8881,1.5785,1.5785,1.5785,1.5785,1.5785,1.5785,0.9933,0.9933,0.9933,0.9933,0.9933,0.9933,1.0302,1.0302,1.0302,1.0302,1.0302,1.0302,0.8574,0.8574,0.8574,0.8574,0.8574,0.8574,0.802,0.802,0.802,0.802,0.802,0.802,1.1537,1.1537,1.1537,1.1537,1.1537,1.1537,1.3386,1.3386,1.3386,1.3386,1.3386,1.3386,0.8881,0.8881,0.8881,0.8881,0.8881],"m":[-0.328,-0.328,-0.387,1.38,1.366,1.346,0.711,0.075,0.075,-1.031,-1.105,-1.328,-1.149,-1.149,-0.971,1.0,0.6,-0.6,-0.833,-0.833,-1.065,0.189,0.033,-0.437,-0.995,-0.995,-1.554,-1.578,-1.58,-1.582,-1.19,-0.798,-0.798,-1.087,-0.444,1.485,0.088,-1.308,-1.308,0.944,1.081,1.492,0.465,0.465,-0.561,-0.613,-0.527,-0.268],"k":1.0155,"below":100.0}},
"road/street-1": {"len":3823.043,"s":[327.5,357.5,392.5,442.5,457.5,502.5,557.5,587.5,715.0,775.0,779.0,785.0,791.0,810.0,853.8,912.5,918.0,926.2,934.5,955.0,1000.0,1060.0,1108.8,1142.5,1172.5,1290.0,1350.0,1353.1,1355.0,1364.0,1375.6,1395.0,1405.0,1411.0,1430.0,1485.0,1545.0,1605.0,2607.5,2637.5,2777.5,2837.5,2844.0,2853.8,2863.5,2885.0,3017.5,3077.5,3092.5,3137.5,3287.5,3317.5,3345.0,3387.5,3391.9,3394.5,3411.2,3525.0,3585.0,3600.0,3645.0],"f":[1.7456,1.0967,1.0967,1.0967,1.1458,1.1458,1.1458,1.5461,1.5461,1.5461,1.5179,1.5179,1.5179,1.3286,1.3286,1.3286,1.3493,1.3493,1.3493,1.5458,1.5458,1.5458,1.5458,1.5458,1.6012,1.6012,1.6012,1.6012,1.6012,1.1966,1.1966,1.1966,1.1966,1.1966,1.2152,1.2152,1.2152,1.2152,1.2152,0.8655,0.8655,0.8655,0.9123,0.9123,0.9123,1.47,1.47,1.47,1.1335,1.1335,1.1335,1.1996,1.1996,1.1996,1.1996,1.1996,1.4023,1.4023,1.4023,1.7456,1.7456],"b":[1.1515,1.2331,1.2331,1.2331,1.2331,1.2331,1.2331,1.0438,1.0438,1.0438,1.0438,1.0438,1.0438,1.1187,1.1187,1.1187,1.1187,1.1187,1.1187,0.9207,0.9207,0.9207,0.9207,0.9207,0.7475,0.7475,0.7475,0.7475,0.7475,0.9307,0.9307,0.9307,0.9307,0.9307,0.9702,0.9702,0.9702,0.9702,0.9702,1.5851,1.5851,1.5851,1.5851,1.5851,1.5851,0.969,0.969,0.969,0.969,0.969,0.969,1.1005,1.1005,1.1005,1.1005,1.1005,1.1515,1.1515,1.1515,1.1515,1.1515],"m":[-0.53,0.278,0.278,-0.17,0.163,1.16,0.2,0.2,-0.76,-1.553,-1.34,-1.02,-0.915,-0.81,-0.81,-0.921,-1.126,-1.433,-1.078,-1.078,-0.723,-0.565,-0.744,-0.829,-0.829,-0.913,-0.342,-1.01,-0.659,-0.309,-0.309,-0.375,-0.521,-0.507,-0.507,-0.494,-0.462,0.039,-0.677,-0.677,-1.394,-0.264,-0.683,-1.311,-0.242,-0.242,0.827,-1.36,-0.838,0.728,0.07,-0.588,-0.588,0.022,-0.576,-1.044,-1.044,-1.513,-1.415,-1.396,-1.337],"k":1.031,"solo":{"s":[327.5,357.5,392.5,442.5,457.5,502.5,557.5,587.5,715.0,775.0,779.0,785.0,791.0,810.0,853.8,912.5,918.0,926.2,934.5,955.0,1000.0,1060.0,1075.0,1108.8,1142.5,1172.5,1290.0,1350.0,1351.2,1353.1,1355.0,1364.0,1375.6,1395.0,1399.0,1405.0,1411.0,1430.0,1485.0,1545.0,1605.0,2607.5,2637.5,2777.5,2837.5,2844.0,2853.8,2863.5,2885.0,3017.5,3077.5,3092.5,3137.5,3287.5,3317.5,3345.0,3387.5,3389.2,3391.9,3394.5,3411.2,3525.0,3585.0,3600.0,3645.0],"f":[1.7525,1.0799,1.0799,1.0799,1.1699,1.1699,1.1699,1.5774,1.5774,1.5774,1.4963,1.4963,1.4963,1.4682,1.4682,1.4682,1.6295,1.6295,1.6295,1.515,1.515,1.515,1.6317,1.6317,1.6317,1.6285,1.6285,1.6285,1.8404,1.8404,1.8404,1.4906,1.4906,1.4906,1.6039,1.6039,1.6039,1.2152,1.2152,1.2152,1.2152,1.2152,0.8655,0.8655,0.8655,0.9123,0.9123,0.9123,1.47,1.47,1.47,1.1335,1.1335,1.1335,1.1956,1.1956,1.1956,1.2051,1.2051,1.2051,1.3503,1.3503,1.3503,1.7525,1.7525],"b":[1.1981,1.2846,1.2846,1.2846,1.2846,1.2846,1.2846,1.0656,1.0656,1.0656,1.0656,1.0656,1.0656,0.9521,0.9521,0.9521,0.9521,0.9521,0.9521,0.8995,0.8995,0.8995,0.8995,0.8995,0.8995,0.928,0.928,0.928,0.928,0.928,0.928,0.8559,0.8559,0.8559,0.8559,0.8559,0.8559,0.9702,0.9702,0.9702,0.9702,0.9702,1.5851,1.5851,1.5851,1.5851,1.5851,1.5851,0.969,0.969,0.969,0.969,0.969,0.969,1.127,1.127,1.127,1.127,1.127,1.127,1.1981,1.1981,1.1981,1.1981,1.1981],"m":[-0.563,0.127,0.127,-0.206,0.185,1.358,-0.06,-0.06,-1.479,-1.587,-1.448,-1.239,-0.918,-0.597,-0.597,-0.859,-1.141,-1.563,-1.009,-1.009,-0.456,-0.459,-0.506,-0.612,-0.96,-0.96,-1.308,-0.162,-0.717,-1.548,-1.049,-0.549,-0.549,-0.483,-0.861,-1.427,-0.961,-0.961,-0.494,-0.462,0.039,-0.677,-0.677,-1.394,-0.264,-0.683,-1.311,-0.242,-0.242,0.827,-1.36,-0.838,0.728,-0.035,-0.799,-0.799,-0.023,-0.194,-0.45,-0.955,-0.955,-1.46,-1.576,-1.495,-1.252],"k":1.031}},
"road/wheel-1": {"len":4328.538,"s":[317.5,347.5,435.0,495.0,510.0,555.0,897.5,927.5,1137.5,1197.5,1200.5,1205.0,1209.5,1225.5,1245.0,1277.5,1292.5,1321.2,1350.0,1380.0,1497.5,1557.5,1564.0,1573.8,1583.5,1605.0,1631.2,1672.5,1687.5,1732.5,2297.5,2327.5,2442.5,2502.5,2517.5,2562.5,2857.5,2887.5,3107.5,3167.5,3182.5,3227.5,3362.5,3392.5,3485.0,3545.0,3556.0,3572.5,3589.0,3615.0,3707.5,3767.5,3772.0,3778.8,3785.5,3805.0,3962.5,4022.5,4025.2,4029.4,4033.5,4046.0,4060.6,4085.0,4100.0,4145.0],"f":[1.0094,1.2577,1.2577,1.2577,1.2825,1.2825,1.2825,1.0655,1.0655,1.0655,1.1112,1.1112,1.1112,0.9703,0.9703,0.9703,0.9869,0.9869,0.9869,1.3315,1.3315,1.3315,1.2895,1.2895,1.2895,1.0539,1.0539,1.0539,1.1564,1.1564,1.1564,1.5088,1.5088,1.5088,1.4426,1.4426,1.4426,1.0739,1.0739,1.0739,1.1296,1.1296,1.1296,1.3971,1.3971,1.3971,1.3202,1.3202,1.3202,0.6215,0.6215,0.6215,0.6882,0.6882,0.6882,1.5576,1.5576,1.5576,1.3424,1.3424,1.3424,1.0188,1.0188,1.0188,1.0094,1.0094],"b":[0.9083,1.0169,1.0169,1.0169,1.0169,1.0169,1.0169,0.9297,0.9297,0.9297,0.9297,0.9297,0.9297,0.9001,0.9001,0.9001,0.9001,0.9001,0.9001,1.1717,1.1717,1.1717,1.1717,1.1717,1.1717,0.8125,0.8125,0.8125,0.8125,0.8125,0.8125,0.7948,0.7948,0.7948,0.7948,0.7948,0.7948,0.9772,0.9772,0.9772,0.9772,0.9772,0.9772,1.3382,1.3382,1.3382,1.3382,1.3382,1.3382,1.193,1.193,1.193,1.193,1.193,1.193,0.7125,0.7125,0.7125,0.7125,0.7125,0.7125,0.9083,0.9083,0.9083,0.9083,0.9083],"m":[-1.3,-1.3,-1.535,-0.784,-0.315,1.089,-0.022,-0.022,-1.134,-1.208,-1.233,-1.27,-1.301,-1.331,-1.331,-1.071,-0.704,-0.0,0.729,0.729,1.459,-0.942,-0.844,-0.697,-0.868,-1.04,-1.04,0.279,0.186,-0.094,0.514,0.514,1.122,-1.231,-0.771,0.609,-0.156,-0.156,-0.921,-0.775,-0.766,-0.74,-0.91,-0.91,-1.081,0.275,-0.44,-1.512,-1.116,-1.116,-0.72,-1.314,-1.204,-1.039,0.138,0.138,1.316,-1.502,-0.376,1.314,0.767,0.22,0.22,0.273,-0.062,-1.066],"k":1.0155},
"road/wheel-2": {"len":6205.463,"s":[287.5,317.5,495.0,555.0,570.0,615.0,687.5,717.5,797.5,857.5,858.8,860.6,862.5,878.8,908.1,952.5,959.5,970.0,980.5,1002.5,1067.5,1127.5,1131.2,1136.9,1142.5,1161.2,1240.0,1300.0,1315.0,1338.8,1362.5,1392.5,1462.5,1522.5,1537.5,1582.5,1997.5,2027.5,2065.0,2117.5,2120.6,2122.5,2138.8,2210.0,2270.0,2330.0,2512.5,2542.5,2715.0,2775.0,2835.0,3572.5,3602.5,3700.0,3760.0,3764.0,3770.0,3776.0,3795.0,3897.5,3957.5,3972.5,4017.5,5227.5,5257.5,5332.5,5392.5,5395.2,5399.4,5403.5,5418.5,5436.9,5467.5,5482.5,5527.5],"f":[1.1403,1.18,1.18,1.18,1.2191,1.2191,1.2191,1.3976,1.3976,1.3976,1.3886,1.3886,1.3886,1.6146,1.6146,1.6146,1.4782,1.4782,1.4782,1.5241,1.5241,1.5241,1.5529,1.5529,1.5529,1.3967,1.3967,1.3967,1.1249,1.1249,1.1249,1.1601,1.1601,1.1601,1.182,1.182,1.182,1.0112,1.0112,1.0112,1.0112,1.0112,1.5475,1.5475,1.5475,1.5475,1.5475,0.9351,0.9351,0.9351,0.9351,0.9351,1.371,1.371,1.371,1.4201,1.4201,1.4201,1.1233,1.1233,1.1233,1.2454,1.2454,1.2454,1.5583,1.5583,1.5583,1.8102,1.8102,1.8102,1.0906,1.0906,1.0906,1.1403,1.1403],"b":[0.9062,1.2534,1.2534,1.2534,1.2534,1.2534,1.2534,0.9027,0.9027,0.9027,0.9027,0.9027,0.9027,0.8212,0.8212,0.8212,0.8212,0.8212,0.8212,0.8252,0.8252,0.8252,0.8252,0.8252,0.8252,0.9671,0.9671,0.9671,0.9671,0.9671,0.9671,0.7564,0.7564,0.7564,0.7564,0.7564,0.7564,1.0686,1.0686,1.0686,1.0686,1.0686,0.924,0.924,0.924,0.924,0.924,1.3015,1.3015,1.3015,1.3015,1.3015,1.0193,1.0193,1.0193,1.0193,1.0193,1.0193,1.09,1.09,1.09,1.09,1.09,1.09,0.773,0.773,0.773,0.773,0.773,0.773,0.9062,0.9062,0.9062,0.9062,0.9062],"m":[0.065,0.065,0.032,-1.357,-1.2,-0.728,-0.831,-0.831,-0.935,-0.207,-0.125,-0.003,-0.089,-0.174,-0.174,-0.509,-0.904,-1.497,-0.697,-0.697,0.104,0.302,0.005,-0.44,-0.17,-0.17,0.1,-0.275,-0.741,-1.479,-0.8,-0.8,-0.121,0.035,0.007,-0.076,-0.52,-0.964,-0.964,-0.765,-0.375,-0.673,-0.673,-0.971,-1.015,-0.872,-0.436,-0.436,0.001,1.488,1.142,-0.219,-0.219,-1.581,-0.889,-1.078,-1.36,-1.075,-1.075,-0.79,-1.535,-0.998,0.611,-0.479,-0.479,-1.57,0.273,-0.001,-0.412,-0.026,0.36,0.36,-0.819,-0.589,0.098],"k":1.031}
}}'''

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
