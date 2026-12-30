#!/usr/bin/python
# weshowspeed.py -- team WeShowSpeed, IBM AI Racing League (Winter 2026).
# Updated version of snakeoil3_gym.py: ONE self-contained file, Python 3 standard library only,
# no external models or data files.
#
#   python weshowspeed.py                     (TORCS: Race -> Practice/Quick Race, driver scr_server, port 3001)
#   python weshowspeed.py -p 3002             (second car of a multi-car race)
#   python weshowspeed.py -t corkscrew        (force the Corkscrew racing line; -t <other> = sensor pilot only)
#   python weshowspeed.py -l run.csv          (per-step telemetry CSV + run summary with lap times)
#
# The SCR client part below (Client, ServerState, DriverAction) is the original snakeoil code;
# the driving logic is in the section "WeShowSpeed pilot" and the function drive() at the end.
#
# Original header:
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
import math
from dataclasses import dataclass, asdict, fields
PI= 3.14159265359

# Track range-finder angles sent in the init message (dense around 0 deg). The pilot uses the same list.
TRACK_ANGLES_STR= "-45 -19 -12 -7 -4 -2.5 -1.7 -1 -.5 0 .5 1 1.7 2.5 4 7 12 19 45"

data_size = 2**17

# == Telemetry logger settings (used only with --log) ==
LOG_FLUSH_EVERY= 50       # Flush CSV to disk every N rows (50 rows ~ 1 s of driving).
OFFTRACK_TRACKPOS= 1.0    # |trackPos| above this counts as off track.
LOG_TRACK_AHEAD_IDX= 9    # Index of the straight-ahead range finder in 'track' (0 deg).

# Initialize help messages
ophelp=  'Options:\n'
ophelp+= ' --host, -H <host>    TORCS server host. [localhost]\n'
ophelp+= ' --port, -p <port>    TORCS port. [3001]\n'
ophelp+= ' --id, -i <id>        ID for server. [SCR]\n'
ophelp+= ' --steps, -m <#>      Maximum simulation steps. 1 sec ~ 50 steps. [100000]\n'
ophelp+= ' --episodes, -e <#>   Maximum learning episodes. [1]\n'
ophelp+= ' --track, -t <track>  corkscrew = racing line, other name = sensor pilot, unknown = auto-detect. [unknown]\n'
ophelp+= ' --stage, -s <#>      0=warm up, 1=qualifying, 2=race, 3=unknown. [3]\n'
ophelp+= ' --debug, -d          Output full telemetry.\n'
ophelp+= ' --log, -l <file.csv> Write per-step telemetry CSV and print a run summary.\n'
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
        self.late= 0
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
            a= TRACK_ANGLES_STR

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
            (opts, args) = getopt.getopt(sys.argv[1:], 'H:p:i:m:e:t:s:l:dhv',
                       ['host=','port=','id=','steps=',
                        'episodes=','track=','stage=','log=',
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
                print((("Server has stopped the race on %d. "+
                        "You were in %d place.") %
                        (self.port,self.S.d['racePos'])))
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
                sockdata= self._newest(sockdata)
                self.S.parse_server_str(sockdata)
                if self.debug:
                    sys.stderr.write("\x1b[2J\x1b[H") # Clear for steady output.
                    print(self.S)
                break # Can now return from this function.

    def _newest(self, sockdata):
        '''We were late: sensor packets are waiting. Drive on the newest one only (and answer once).'''
        self.late= 0
        self.so.setblocking(False)
        try:
            while True:
                try:
                    data= self.so.recvfrom(data_size)[0].decode('utf-8')
                except socket.error:
                    return sockdata
                if data.startswith('(') :
                    sockdata= data
                    self.late+= 1
        finally:
            self.so.settimeout(1)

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
            self.d[w[0]]= destringify(w[1:])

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
                          "---  ", ".__  ", "-._  ", "'-.  ", "'\\.  ", "'|.  ",
                          "  |  ", "  .|'", "  ./'", "  .-'", "  _.-", "  __.",
                          "  ---", "  --.", "  -._", "  -..", "  '\\.", "  '|."  ]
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
              'steer', 'accel', 'brake', 'gear_cmd']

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

    def log(self, S, R):
        '''S = server state dict (c.S.d), R = driver action dict (c.R.d).'''
        self.steps+= 1
        track= S.get('track')
        if type(track) is list and len(track) > LOG_TRACK_AHEAD_IDX:
            track_ahead= track[LOG_TRACK_AHEAD_IDX]
            track_min= min(track)
        else:
            track_ahead, track_min= '', ''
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
                         R.get('brake', ''), R.get('gear', '')])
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

# =====================================================================================================
# ==  WeShowSpeed pilot                                                                             ==
# =====================================================================================================
# Two layers, both plain Python (standard library):
#  * ExpertDriver -- sensor-only pilot for ANY track: free-direction pure pursuit on the 19 range finders,
#    speed from the curve radius seen by the sensors and the braking distance, ABS / traction control,
#    self-calibrating gearbox, stuck detection with reversing.
#  * MapDriver    -- on Corkscrew: follows a precomputed racing line (offset to the centre line and
#    target speed for every metre of the lap, the CORKSCREW_* constants below). The sensor expert keeps
#    running underneath as the safety layer: big deviation from the line, |trackPos| >= 1, a bad heading
#    or a damage jump switch to it for a while, then the car rejoins the line.
# Track choice: -t corkscrew forces the line, -t <other> forces the sensor pilot; by default Corkscrew is
# recognised at the first packet (distFromStart on the grid + track width) and the line is dropped for
# good if it keeps disagreeing with the car (repeated fallbacks during the first laps).
# Conventions (SCR): angle > 0 = track axis to the LEFT of the car heading; trackPos > 0 = left of the
# axis; steer > 0 = left; range finder angles < 0 = left side.

G= 9.81
DT= 0.02                      # SCR control step, s
TRACK_ANGLES= tuple(float(x) for x in TRACK_ANGLES_STR.split())
GEAR_RATIOS= (3.9, 2.9, 2.3, 1.87, 1.68, 1.54, 1.46)   # car1-ow1 forward gears 1..7 (prior, learned online)


def _clip(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


class Params(object):
    '''Sensor-expert parameters. Defaults = hand-made baseline; EXPERT_TUNED (below) = values found by
    Evolution Strategies over many tracks; they are applied by make_params().'''
    mu= 1.95; df= 0.002; geom_a= 1.0; geom_c= 4.5; a_brake= 18.0; df_brake= 0.0012; d_margin= 8.0
    v_corner_min= 14.0; v_max= 95.0; grip_margin= 0.0; k_comb= 0.0; comb_min= 0.3; geom_e= 1.1
    edge_rmin= 30.0; width_default= 12.0
    wheelbase= 2.95; steer_lock= 0.366; look_t= 0.8; look_min= 12.0; look_max= 60.0; group_frac= 0.92
    k_ang= 1.5; k_pos= 0.15; edge_pos= 0.75; k_edge= 2.0; edge_v= 0.7; k_lat= 0.3; steer_rate= 0.12
    k_acc= 0.35; k_brk= 0.5; brake_dead= 0.5; k_fc= 0.0; abs_slip= 0.12; tcs_slip= 0.10
    r_front= 0.302; r_rear= 0.315
    up_rpm= 17800.0; down_rpm= 15500.0; shift_hold= 12
    up_frac= 0.95; lim_steps= 25; lim_dv= 0.3; lim_below= 0.9
    stuck_steps= 50; reverse_steps= 100; v_reverse= 4.0; align_max= 1.0; v_recover= 7.0

    def __init__(self, **kw):
        for k, v in kw.items():
            if not hasattr(Params, k):
                raise KeyError('unknown expert param %s' % k)
            setattr(self, k, v)


class MapParams(object):
    '''Racing-line (map mode) runtime parameters; CORKSCREW_MAP (below) overrides them.'''
    v_scale= 1.0; t_lead= 0.0; look_t= 0.4; look_min= 8.0; look_max= 45.0; k_e= 0.05; k_ang= 0.0
    k_acc_m= 3.0; k_brk_m= 0.5; brake_dead_m= 0.8
    dev_max= 4.0; dev_back= 2.0; v_check= 10.0; ang_max= 0.5; dmg_jump= 30.0; fb_m= 150.0
    tc_slip= 0.25; tc_slip_run= 0.12; tc_steer= 0.6; tc_ki= 2.0; tc_v0= 2.0
    launch_d= 150.0; launch_blend= 1.0; up_rpm_m= 18600.0; abs_slip_m= 0.0
    # standing start (racing line only; 0 = off): launch slip target (replaces tc_slip; large = the rear wheels
    # may spin freely), no downshifts before launch_nodown m, clutch slip for launch_clutch_t s after the green
    # light, short pure-pursuit look-ahead (catches the yaw of the spinning rear) before launch_d m
    launch_slip= 20.0; launch_nodown= 150.0; launch_clutch= 0.65; launch_clutch_t= 0.4; launch_look_min= 4.0

    ke_lim= 0.0; off_d= 1.0; off_k= 0.0; brk_full= 0.0

    def __init__(self, **kw):
        for k, v in kw.items():
            if not hasattr(MapParams, k):
                raise KeyError('unknown map param %s' % k)
            setattr(self, k, v)


class ExpertDriver(object):
    '''Sensor-only pilot: ExpertDriver(params)(sensors) -> dict(accel, brake, gear, steer, clutch).
    All memory lives in the object; the same sensor stream gives the same actions.'''

    def __init__(self, params=None, angles=TRACK_ANGLES, tac=None):
        self.p= params if params is not None else Params()
        self.tac= tac   # C17 Tactics or None (no opponent logic)
        self.phi= [-math.radians(a) for a in angles]   # ray angle, positive = left
        self.reset()

    def reset(self):
        if getattr(self, 'tac', None) is not None:
            self.tac.reset()
        self.steer= 0.0
        self.gear= 1
        self.shift_cnt= 0
        self.rpm_max= 0.0        # highest in-gear rpm seen
        self.rpm_lim= 0.0        # learned rev limiter (0 = not learned)
        self.plat_ref= 0.0
        self.plat_n= 0
        self.plat_sum= 0.0
        self.ratio= {}           # gear -> [EMA of rpm / rear wheel spin, samples]
        self.width= self.p.width_default
        self.stuck_cnt= 0
        self.rev_cnt= 0
        self.tp_prev= 0.0

    # ---------------------------------------------------------------- geometry from the range finders
    def _free_direction(self, track):
        '''Longest ray and the mean angle of the contiguous group of near-longest rays.'''
        n= len(track)
        k= max(range(n), key=lambda i: track[i])
        dmax= track[k]
        thr= self.p.group_frac * dmax
        lo, hi= k, k
        while lo > 0 and track[lo - 1] >= thr:
            lo-= 1
        while hi < n - 1 and track[hi + 1] >= thr:
            hi+= 1
        wsum= sum(track[i] for i in range(lo, hi + 1))
        phi= sum(self.phi[i] * track[i] for i in range(lo, hi + 1)) / wsum
        return dmax, phi

    def _edge_curvature(self, track, phi_free, tp, ang):
        '''Max |curvature| of the circle through the car that passes through a ray endpoint on the track
        edge (rays left of the free direction hit the left edge, the others the right edge).'''
        w= self.width
        dl, dr= 0.5 * (1.0 - tp) * w, 0.5 * (1.0 + tp) * w
        kmax= 0.0
        for i, r in enumerate(track):
            if r < self.p.edge_rmin or r > 195.0 or abs(self.phi[i] - phi_free) < 1e-6:
                continue
            e= dl if self.phi[i] > phi_free else -dr
            th= self.phi[i] - ang
            y= r * math.sin(th)
            den= r * r - e * e
            if den > 1.0:
                k= abs(2.0 * (y - e) / den)
                if k > kmax:
                    kmax= k
        return kmax

    def _update_width(self, s, track):
        # on a straight, aligned with the axis: perpendicular distances of the +-45 deg rays
        if abs(s['angle']) < 0.05 and abs(s['trackPos']) < 0.9 and track[9] > 120:
            dl= track[0] * math.sin(math.radians(45) + s['angle'])
            dr= track[-1] * math.sin(math.radians(45) - s['angle'])
            w= dl + dr
            if 6.0 < w < 30.0 and track[0] < 190 and track[-1] < 190:
                self.width+= 0.05 * (w - self.width)

    def target_speed(self, dist, alpha, v=0.0, kappa=0.0, r_edge=1e6):
        '''Corner speed from the smallest of three radius estimates (sight distance, free-direction angle,
        edge points) and the braking-distance limit with aero drag/downforce.'''
        p= self.p
        mu= p.mu * (1.0 - p.grip_margin)
        r= max(dist, 1.0) ** 2 / (p.geom_c * self.width)
        if alpha > 0.02:
            r= min(r, p.geom_a * self.width / (2.0 * (1.0 - math.cos(alpha))))
        r= min(r, r_edge)
        den= 1.0 - mu * p.df * r
        v_curve= math.sqrt(mu * G * r / den) if den > 0.05 else p.v_max
        u= min(1.0, v * v * kappa / (mu * (G + p.df * v * v)))
        f= 1.0 - p.k_comb * (1.0 - max(p.comb_min, math.sqrt(1.0 - u * u)))
        a_b= p.a_brake * f * (1.0 - p.grip_margin)
        d= max(dist - p.d_margin, 0.0)
        c= p.df_brake
        if c > 1e-6:
            q= a_b / c
            v_brake= math.sqrt((p.v_corner_min ** 2 + q) * math.exp(min(2.0 * c * d, 20.0)) - q)
        else:
            v_brake= math.sqrt(p.v_corner_min ** 2 + 2.0 * a_b * d)
        return min(v_curve, v_brake, p.v_max), r

    # ---------------------------------------------------------------- main
    def __call__(self, s):
        if self.rev_cnt > 0:
            return self._reverse(s)
        st, v_t= self._plan(s)
        if self.tac is not None:
            st, v_t= self._tactics_sensor(s, st, v_t)
        return self._finish(s, st, v_t)

    def _tactics_sensor(self, s, st, v_t):
        '''C17 sensor mode: following cap, side protection and passing through a trackPos target.'''
        half= 0.5 * self.width
        plan= self.tac.step_sensor(s, half, v_t)
        if plan is None:
            return st, v_t
        tp= s['trackPos']
        tgt= plan.tp_tgt if plan.tp_tgt is not None else tp
        lim= tgt
        if plan.lim_hi is not None:
            lim= min(lim, plan.lim_hi / half)
        if plan.lim_lo is not None:
            lim= max(lim, plan.lim_lo / half)
        if lim != tgt:
            self.tac.log_event('lat', tgt * half, lim * half)
        if lim != tp:
            st+= self.tac.p.k_tp * (lim - tp)
        return st, plan.speed(v_t)

    def _plan(self, s):
        '''Sensor plan: raw steer command (before the rate limit) and target speed, m/s.'''
        p= self.p
        track= s['track']
        v= s['speedX'] / 3.6
        tp= s['trackPos']
        ang= s['angle']
        on_track= abs(tp) < 1.0 and track[9] >= 0
        aligned= abs(ang) < p.align_max
        if on_track and aligned:
            self._update_width(s, track)
            dist, phi= self._free_direction(track)
            kappa= abs(math.tan(self.steer * p.steer_lock)) / p.wheelbase   # kinematic path curvature
            r_edge= 1e6
            if p.geom_e > 0:
                ke= self._edge_curvature(track, phi, tp, ang)
                if ke > 1e-6:
                    r_edge= p.geom_e / ke
            v_t, _r= self.target_speed(dist, abs(phi), v, kappa, r_edge)
            ld= _clip(p.look_t * v, p.look_min, p.look_max)
            ld= min(ld, dist)
            delta= math.atan2(2.0 * p.wheelbase * math.sin(phi), max(ld, 1.0))
            st= (delta + p.k_ang * ang) / p.steer_lock - p.k_pos * tp
            if abs(tp) > p.edge_pos:
                st-= p.k_edge * (tp - math.copysign(p.edge_pos, tp))
            # drift governor: sliding towards an edge -> cap the speed below the current one
            tp_rate= (tp - self.tp_prev) / DT
            if abs(tp) > p.edge_v and tp * tp_rate > 0:
                v_t= min(v_t, v * (1.0 - p.k_lat * (abs(tp) - p.edge_v)))
        else:
            # off track or badly misaligned: rays are useless -> turn to the track axis at low speed
            v_t= p.v_recover
            st= (ang - 0.5 * _clip(tp, -1.0, 1.0) * (1.0 if abs(ang) < 1.0 else 0.0)) / p.steer_lock
        self.tp_prev= tp
        return st, v_t

    def _finish(self, s, st, v_t, gains=None):
        '''Steer rate limit, pedals (ABS/TCS), gearbox, stuck detector.'''
        p= self.p
        v= s['speedX'] / 3.6
        st= _clip(st, -1.0, 1.0)
        st= _clip(st, self.steer - p.steer_rate, self.steer + p.steer_rate)
        self.steer= st
        accel, brake= self._pedals(s, v, v_t, gains)
        gear= self._gearbox(s, v, accel)
        # stuck: trying to go forward but not moving -> reverse (not during the start countdown)
        if v < 1.0 and accel > 0.1 and s.get('curLapTime', 1.0) > 0.0 and s.get('gear', 1) >= 1:
            self.stuck_cnt+= 1
        else:
            self.stuck_cnt= 0
        if self.stuck_cnt > p.stuck_steps:
            self.stuck_cnt= 0
            self.rev_cnt= p.reverse_steps
        return {'accel': accel, 'brake': brake, 'gear': gear, 'steer': st, 'clutch': 0.0}

    def _pedals(self, s, v, v_t, gains=None):
        p= self.p
        k_acc, k_brk, dead= (p.k_acc, p.k_brk, p.brake_dead) if gains is None else gains
        err= v_t - v
        accel, brake= 0.0, 0.0
        if err > 0:
            accel= _clip(k_acc * err + 0.2, 0.0, 1.0)
        elif -err > dead:
            brake= _clip(k_brk * (-err - dead) + 0.1, 0.0, 1.0)
        w= s.get('wheelSpinVel', [0.0, 0.0, 0.0, 0.0])
        if v > 3.0 and len(w) == 4:
            wf= 0.5 * (w[0] + w[1]) * p.r_front
            wr= 0.5 * (w[2] + w[3]) * p.r_rear
            if brake > 0:   # ABS: release in proportion to the excess slip of the slowest axle
                slip= (v - min(wf, wr)) / v
                if slip > p.abs_slip:
                    brake*= max(0.0, 1.0 - 4.0 * (slip - p.abs_slip) / p.abs_slip)
            if accel > 0:   # TCS on the driven (rear) wheels
                slip= (wr - v) / v
                if slip > p.tcs_slip:
                    accel*= max(0.0, 1.0 - 4.0 * (slip - p.tcs_slip) / p.tcs_slip)
        elif accel > 0 and len(w) == 4 and v <= 3.0:
            accel= min(accel, 0.6)   # launch
        accel*= 1.0 - 0.5 * min(1.0, abs(self.steer)) ** 2   # friction circle
        brake*= 1.0 - p.k_fc * min(1.0, abs(self.steer))
        return accel, brake

    def _learn_engine(self, s, v, accel, up_rpm):
        '''Online rev-limiter (full throttle, rpm near max, speed not growing) and per-gear ratio estimates.'''
        p= self.p
        rpm, g= s['rpm'], self.gear
        if self.shift_cnt > 0 or g < 1 or v < 5.0 or int(s.get('gear', g)) != g:
            self.plat_n= 0
            return
        self.rpm_max= max(self.rpm_max, rpm)
        w= s.get('wheelSpinVel', [])
        if len(w) == 4:
            wr= 0.5 * (w[2] + w[3])
            if wr > 1.0 and abs(wr * p.r_rear - v) < 0.03 * v:
                e= self.ratio.setdefault(g, [rpm / wr, 0])
                e[0]+= 0.05 * (rpm / wr - e[0])
                e[1]+= 1
        if accel >= 0.95 and g < len(GEAR_RATIOS) and 0.9 * self.rpm_max <= rpm < p.lim_below * up_rpm:
            if self.plat_n == 0:
                self.plat_ref, self.plat_sum= v, 0.0
            self.plat_n+= 1
            self.plat_sum+= rpm
            if abs(v - self.plat_ref) > p.lim_dv:
                self.plat_n= 0
            elif self.plat_n >= p.lim_steps:
                self.rpm_lim= self.plat_sum / self.plat_n
                self.plat_n= 0
        else:
            self.plat_n= 0

    def _ratio_down(self, g):
        a, b= self.ratio.get(g - 1), self.ratio.get(g)
        if a and b and a[1] >= 20 and b[1] >= 20:
            return a[0] / b[0]
        return GEAR_RATIOS[g - 2] / GEAR_RATIOS[g - 1]

    def _gearbox(self, s, v, accel=0.0, up_rpm=None):
        p= self.p
        up_rpm= p.up_rpm if up_rpm is None else up_rpm
        rpm= s['rpm']
        g= self.gear
        self._learn_engine(s, v, accel, up_rpm)
        if self.shift_cnt > 0:
            self.shift_cnt-= 1
            return g
        k= 1.0
        if self.rpm_lim > 0:
            k= min(1.0, p.up_frac * self.rpm_lim / up_rpm)
        if g < 1:
            g= 1
        if g < len(GEAR_RATIOS) and rpm > k * up_rpm:
            g+= 1
        elif g > 1 and rpm * self._ratio_down(g) < k * p.down_rpm:
            g-= 1
        if g != self.gear:
            self.shift_cnt= p.shift_hold
        self.gear= g
        return g

    def _reverse(self, s):
        self.rev_cnt-= 1
        ang= s['angle']
        tp= s['trackPos']
        st= _clip(-(ang - 0.3 * tp) / self.p.steer_lock, -1.0, 1.0)   # backing up: steering is mirrored
        self.steer= st
        self.gear= -1
        if self.rev_cnt == 0 or (abs(ang) < 0.5 and self.rev_cnt < self.p.reverse_steps - 40):
            self.rev_cnt= 0
            self.gear= 1
        v= -s['speedX'] / 3.6
        accel= 0.4 if v < self.p.v_reverse else 0.0
        brake= 0.3 if v > self.p.v_reverse + 2.0 else 0.0
        return {'accel': accel, 'brake': brake, 'gear': -1, 'steer': st, 'clutch': 0.0}


class MapDriver(ExpertDriver):
    '''ExpertDriver + racing-line table. table=None -> exactly the sensor expert.
    Table: per metre of the centre line s = i*step: e (line offset, m, + = left like trackPos), v (target
    speed, m/s), hd (centre-line heading); cx, cy are rebuilt from hd. s = distFromStart mod length.'''

    def __init__(self, params=None, mparams=None, table=None, tac=None):
        self.mp= mparams if mparams is not None else MapParams()
        self.tab= table
        if table is not None:
            self.L= float(table['length'])
            self.step= float(table['step'])
            self.n= len(table['e'])
            self.half= 0.5 * float(table['width'])
        ExpertDriver.__init__(self, params, tac=tac)
        if self.tac is not None and table is not None and self.tac.geo_map is None:
            self.tac.geo_map= TableGeom(table)

    def reset(self):
        ExpertDriver.reset(self)
        self.fb_until= None    # travelled distance until which the sensor fallback is forced
        self.travel= 0.0       # unwrapped distance along the track
        self.s_prev= None
        self.dmg_prev= None
        self.n_fb= 0           # number of fallback entries
        self.tc= 1.0           # traction-control throttle ceiling
        self.map_mode= False   # last step drove on the table
        self.e0= None          # grid offset to the line at a standing start (launch blend)
        self.standing= False   # the first packet came at standstill (launch aids on)

    # ---------------------------------------------------------------- traction / gearbox (map mode)
    def _pedals(self, s, v, v_t, gains=None):
        '''Map mode: smooth traction control -- the throttle is capped by a ceiling integrated from the
        driven-wheel slip error (target tc_slip during the launch -- launch_slip from a standstill --, tc_slip_run
        after it).'''
        mp= self.mp
        launch= self.travel < mp.launch_d
        if launch:
            target= mp.launch_slip if (self.standing and mp.launch_slip > 0) else mp.tc_slip
        else:
            target= mp.tc_slip_run
        if not launch:   # lateral grip in use on a corner exit -> less longitudinal slip allowed
            target*= max(0.2, 1.0 - mp.tc_steer * min(1.0, abs(self.steer)))
        if gains is None or mp.tc_ki <= 0 or target <= 0:
            self.tc= 1.0
            return ExpertDriver._pedals(self, s, v, v_t, gains)
        p= self.p
        k_acc, k_brk, dead= gains
        err= v_t - v
        accel, brake= 0.0, 0.0
        if err > 0:
            accel= _clip(k_acc * err + 0.2, 0.0, 1.0)
        elif -err > dead:
            brake= _clip(k_brk * (-err - dead) + 0.1, 0.0, 1.0)
            if mp.brk_full > 0 and -err > mp.brk_full:
                brake= 1.0
        w= s.get('wheelSpinVel', [])
        if len(w) == 4:
            wf= 0.5 * (w[0] + w[1]) * p.r_front
            wr= 0.5 * (w[2] + w[3]) * p.r_rear
            if brake > 0 and v > 3.0:
                ab= mp.abs_slip_m if mp.abs_slip_m > 0 else p.abs_slip
                slip_b= (v - min(wf, wr)) / v
                if slip_b > ab:
                    brake*= max(0.0, 1.0 - 4.0 * (slip_b - ab) / ab)
            slip= (wr - v) / max(v, mp.tc_v0)
            self.tc= _clip(self.tc + mp.tc_ki * (target - slip), 0.0, 1.0)
            accel= min(accel, self.tc)
        accel*= 1.0 - 0.5 * min(1.0, abs(self.steer)) ** 2
        brake*= 1.0 - p.k_fc * min(1.0, abs(self.steer))
        return accel, brake

    def _gearbox(self, s, v, accel=0.0, up_rpm=None):
        g0= self.gear
        if self.map_mode and self.mp.up_rpm_m > 0:
            g= ExpertDriver._gearbox(self, s, v, accel, self.mp.up_rpm_m)
        else:
            g= ExpertDriver._gearbox(self, s, v, accel)
        if self.map_mode and self.standing and self.travel < self.mp.launch_nodown and 1 <= g < g0:
            # standing start, rear wheels spinning: no downshift on the rpm dip after an upshift
            self.gear= g= g0
            self.shift_cnt= 0
        return g

    # ---------------------------------------------------------------- table access
    def _idx(self, s):
        x= (s % self.L) / self.step
        i= int(x)
        return i % self.n, x - i

    def _at(self, key, s):
        i, f= self._idx(s)
        a= self.tab[key]
        return a[i] + (a[(i + 1) % self.n] - a[i]) * f

    def _pose(self, s):
        i, f= self._idx(s)
        j= (i + 1) % self.n
        cx, cy= self.tab['cx'], self.tab['cy']
        x= cx[i] + (cx[j] - cx[i]) * f
        y= cy[i] + (cy[j] - cy[i]) * f
        h0, h1= self.tab['hd'][i], self.tab['hd'][j]
        dh= (h1 - h0 + math.pi) % (2 * math.pi) - math.pi
        return x, y, h0 + dh * f

    def _blend(self, travel):
        '''Standing start: the reference line fades from the grid slot to the racing line over launch_d m.'''
        if not self.e0 or travel >= self.mp.launch_d:
            return 0.0
        return self.e0 * 0.5 * (1.0 + math.cos(math.pi * max(travel, 0.0) / self.mp.launch_d))

    def _vmin_ahead(self, s, d):
        i, _f= self._idx(s)
        k= int(d / self.step) + 2
        v= self.tab['v']
        m= v[i]
        for j in range(1, k + 1):
            vj= v[(i + j) % self.n]
            if vj < m:
                m= vj
        return m

    # ---------------------------------------------------------------- main
    def __call__(self, s):
        if self.tab is None:
            self.map_mode= False
            return ExpertDriver.__call__(self, s)
        if self.rev_cnt > 0:
            self.map_mode= False
            return self._reverse(s)
        mp= self.mp
        v= s['speedX'] / 3.6
        tp= s['trackPos']
        ang= s['angle']
        pos= s.get('distFromStart', 0.0) % self.L
        if self.s_prev is not None:   # unwrapped travel
            d= pos - self.s_prev
            if d < -0.5 * self.L:
                d+= self.L
            elif d > 0.5 * self.L:
                d-= self.L
            self.travel+= d
        self.s_prev= pos

        # the sensor plan always runs (keeps the expert's memory warm; used as the fallback)
        st_s, vt_s= self._plan(s)

        if self.e0 is None:   # only a standing start blends from the grid slot
            self.e0= tp * self.half - self._at('e', pos) if (v < 5.0 and mp.launch_blend > 0) else 0.0
            self.standing= v < 5.0
        e_ref= self._at('e', pos) + self._blend(self.travel)
        plan= None
        if self.tac is not None and self.tab is not None:   # C17 (None = nobody of interest -> bit-exact solo)
            plan= self.tac.step_map(s, pos, self.travel, lambda dx: self._at('e', pos + dx) + self._blend(self.travel + dx))
            if plan is not None:
                e_ref= plan.e_at(0.0, e_ref)
        dev= tp * self.half - e_ref
        dmg= s.get('damage', 0.0)
        jump= self.dmg_prev is not None and dmg - self.dmg_prev > mp.dmg_jump
        self.dmg_prev= dmg
        e_1= self._at('e', pos + 1.0) + self._blend(self.travel + 1.0)
        if plan is not None:
            e_1= plan.e_at(1.0, e_1)
        de= e_1 - e_ref
        head_err= ang + math.atan(de)   # heading error to the line tangent
        hard= abs(head_err) > mp.ang_max or abs(tp) >= 1.0 or jump
        if self.fb_until is None:
            if hard or (abs(dev) > mp.dev_max and v > mp.v_check):
                self.n_fb+= 1
                self.fb_until= self.travel + mp.fb_m
        elif hard:
            self.fb_until= self.travel + mp.fb_m
        if self.fb_until is not None and self.travel >= self.fb_until and abs(dev) < mp.dev_back \
                and abs(head_err) < 0.5 * mp.ang_max:
            self.fb_until= None
        self.map_mode= self.fb_until is None
        if not self.map_mode:
            if plan is not None:
                vt_s= plan.speed(vt_s)
            return self._finish(s, st_s, vt_s)

        # pure pursuit on the racing line
        lmin= mp.look_min
        if self.standing and mp.launch_look_min > 0 and self.travel < mp.launch_d:
            lmin= mp.launch_look_min
        ld= _clip(mp.look_t * v, lmin, mp.look_max)
        x0, y0, h0= self._pose(pos)
        e_c= tp * self.half
        px, py= x0 - math.sin(h0) * e_c, y0 + math.cos(h0) * e_c
        hc= h0 - ang   # car heading
        s_t= pos + ld
        x1, y1, h1= self._pose(s_t)
        e_t= self._at('e', s_t) + self._blend(self.travel + ld)
        if plan is not None:
            e_t= plan.e_at(ld, e_t, log=True)
        tx, ty= x1 - math.sin(h1) * e_t - px, y1 + math.cos(h1) * e_t - py
        lx= math.cos(hc) * tx + math.sin(hc) * ty
        ly= -math.sin(hc) * tx + math.cos(hc) * ty
        alpha= math.atan2(ly, lx)
        dd= max(math.hypot(lx, ly), 1.0)
        delta= math.atan2(2.0 * self.p.wheelbase * math.sin(alpha), dd)
        st= (delta + mp.k_ang * head_err) / self.p.steer_lock - mp.k_e * (dev if mp.ke_lim <= 0 else _clip(dev, -mp.ke_lim, mp.ke_lim))

        v_t= mp.v_scale * self._vmin_ahead(pos, max(v * mp.t_lead, 0.0))
        if plan is not None:
            v_t= plan.speed(v_t)
        if plan is not None and mp.off_k > 0 and abs(dev) > mp.off_d:   # far from the reference line (traffic): slow down until back
            v_t= min(v_t, self._at('v', pos) * max(0.6, 1.0 - mp.off_k * (abs(dev) - mp.off_d)))
        a= self._finish(s, st, v_t, (mp.k_acc_m, mp.k_brk_m, mp.brake_dead_m))
        t= s.get('curLapTime', -1.0)
        if self.standing and mp.launch_clutch > 0 and 0.0 < t < mp.launch_clutch_t and self.travel < 100.0:
            # first tenths after the green light: slip the clutch -- the engine keeps the countdown revs (torque
            # band) instead of dropping to tickover with the wheels locked to it
            a['clutch']= mp.launch_clutch
        return a


# >>> C17 tactics (generated by ws_pilot/submit/inline_tactics.py from ws_pilot/tactics) >>>
# --- tracker.py
SECTOR_HALF = math.radians(5.0)
SIG_SECT = math.radians(10.0) / math.sqrt(12.0)   # std of a uniform +-5 deg bearing error


def sector_bearing(i):
    """Centre bearing (rad, car frame, left > 0) of opponents sector i."""
    return math.radians(175.0 - 10.0 * i)


def sector_of(rel_bearing):
    """Inverse (for tests / simulation): sector index of a car at bearing rel_bearing (rad, car frame, left > 0)."""
    car_angle = -math.degrees(rel_bearing)
    car_angle = (car_angle + 180.0) % 360.0 - 180.0
    i = int(math.floor((180.0 + car_angle) / 10.0))
    return min(max(i, 0), 35)


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class AxisFrame:
    """Sensor mode: flat track frame around our car (no map). e_c = our lateral offset, ang = SCR angle."""

    def __init__(self, e_c, ang):
        self.e_c = e_c
        self.ang = ang

    def to_track(self, d, th):
        """-> (ds, e, rel): along / lateral offset and the bearing relative to the local track axis."""
        a = th - self.ang
        return d * math.cos(a), self.e_c + d * math.sin(a), a


class MapFrame:
    """Map mode: geo has pose(s) -> (x, y, heading) of the centre line (s wraps inside geo)."""

    def __init__(self, geo, pos, e_c, ang):
        self.geo = geo
        self.pos = pos
        x0, y0, h0 = geo.pose(pos)
        self.px = x0 - math.sin(h0) * e_c
        self.py = y0 + math.cos(h0) * e_c
        self.hc = h0 - ang
        self.e_c = e_c
        self.ang = ang

    def to_track(self, d, th):
        a = self.hc + th
        qx = self.px + d * math.cos(a)
        qy = self.py + d * math.sin(a)
        rel = th - self.ang
        so = self.pos + d * math.cos(rel)   # flat guess, then Newton on the centre line
        e = 0.0
        h = 0.0
        for _k in range(6):
            cx, cy, h = self.geo.pose(so)
            dx, dy = qx - cx, qy - cy
            along = dx * math.cos(h) + dy * math.sin(h)
            e = -dx * math.sin(h) + dy * math.cos(h)
            so += along
            if abs(along) < 1e-3:
                break
        return so - self.pos, e, _wrap(a - h)


class Opp:
    __slots__ = ("id", "x", "v", "p11", "p12", "p22", "e_lo", "e_hi", "age", "miss", "d", "th", "seen")

    def __init__(self, oid, x, v, r, e_lo, e_hi, d, th):
        self.id = oid
        self.x = x            # unwrapped travel coordinate of the opponent (same axis as ours)
        self.v = v            # along-track speed (centre-line metres per second)
        self.p11 = r
        self.p12 = 0.0
        self.p22 = 10.0 ** 2
        self.e_lo = e_lo
        self.e_hi = e_hi
        self.age = 1
        self.miss = 0
        self.d = d            # last measured centre distance
        self.th = th          # last measured bearing (sector centre, car frame)
        self.seen = True      # measured in this step

    @property
    def e(self):
        return 0.5 * (self.e_lo + self.e_hi)

    @property
    def e_unc(self):
        return 0.5 * (self.e_hi - self.e_lo)

    @property
    def v_sd(self):
        return math.sqrt(max(self.p22, 0.0))


class Tracker:
    def __init__(self, acc_sd=10.0, lat_v=3.0, miss_max=50, gate_s=4.0, gate_e=2.5, gate_k=0.12, r_min=0.05,
                 e_floor=0.15):
        self.acc_sd = acc_sd      # m/s^2, process noise of the along-track filter
        self.lat_v = lat_v        # m/s, lateral speed bound w.r.t. the predicted line (interval growth)
        self.miss_max = miss_max  # steps a track coasts without a measurement
        self.gate_s = gate_s      # association gates: gate + gate_k * d  (m)
        self.gate_e = gate_e
        self.gate_k = gate_k
        self.r_min = r_min        # m, floor of the along-track measurement std
        self.e_floor = e_floor    # m, minimum half-width of the lateral interval
        self.reset()

    def reset(self):
        self.opps = []
        self.next_id = 1
        self.n_meas = 0
        self.n_reset = 0

    # ------------------------------------------------------------------ measurements
    @staticmethod
    def measure(opponents, frame, d_max=199.0, e_max=None):
        """-> list of (ds, e_lo, e_hi, r_s, d, th): along-track offset (sector centre), lateral interval of the
        sector arc (half-width d sin 5 deg projected on the local track normal), along-track measurement variance,
        distance, bearing. e_max: projections farther than this from the centre line are dropped (another branch
        of the track close in the world, or a car far off the track)."""
        out = []
        sh = math.sin(SECTOR_HALF)
        for i, d in enumerate(opponents):
            if d >= d_max or d <= 0.0:
                continue
            th = sector_bearing(i)
            ds, e, rel = frame.to_track(d, th)
            if e_max is not None and abs(e) > e_max:
                continue
            w = d * sh
            hw = w * abs(math.cos(rel)) + 0.05
            r = (w * math.sin(rel)) ** 2 / 3.0
            out.append((ds, e - hw, e + hw, r, d, th))
        return out

    # ------------------------------------------------------------------ update
    def update(self, meas, x_us, dt, v_us, line_e=None):
        """meas: Tracker.measure output; x_us: our unwrapped travel; v_us: our along-track speed (init of new
        tracks); line_e(dx) -> table line offset at our position + dx (map mode, None: flat). Returns opps."""
        q = self.acc_sd ** 2
        dt2 = dt * dt
        for o in self.opps:   # predict
            ds_old = o.x - x_us
            o.x += o.v * dt
            o.p11 += dt * (2.0 * o.p12 + dt * o.p22) + q * dt2 * dt2 / 4.0
            o.p12 += dt * o.p22 + q * dt2 * dt / 2.0
            o.p22 += q * dt2
            grow = self.lat_v * dt
            if line_e is not None:
                sh = line_e(o.x - x_us) - line_e(ds_old)
                if abs(sh) < 1.0:
                    o.e_lo += sh
                    o.e_hi += sh
            o.e_lo -= grow
            o.e_hi += grow
            o.seen = False
        # association: all candidate pairs within the gates, cheapest first
        pairs = []
        for j, (ds, lo, hi, r, d, th) in enumerate(meas):
            em = 0.5 * (lo + hi)
            gs = self.gate_s + self.gate_k * d
            ge = self.gate_e + self.gate_k * d
            for k, o in enumerate(self.opps):
                es = (o.x - x_us) - ds
                if abs(es) > gs:
                    continue
                ee = 0.0
                if em < o.e_lo:
                    ee = o.e_lo - em
                elif em > o.e_hi:
                    ee = em - o.e_hi
                if ee > ge:
                    continue
                pairs.append(((es / gs) ** 2 + (ee / ge) ** 2, j, k))
        pairs.sort()
        used_m, used_o = set(), set()
        for _c, j, k in pairs:
            if j in used_m or k in used_o:
                continue
            used_m.add(j)
            used_o.add(k)
            self._correct(self.opps[k], meas[j], x_us)
        for j, m in enumerate(meas):
            if j in used_m:
                continue
            ds, lo, hi, r, d, th = m
            o = Opp(self.next_id, x_us + ds, v_us, max(r, self.r_min ** 2), lo, hi, d, th)
            self._floor(o)
            self.next_id += 1
            self.opps.append(o)
        keep = []
        for o in self.opps:
            if not o.seen and o.age > 1:
                o.miss += 1
            if o.miss <= self.miss_max and abs(o.x - x_us) < 210.0:
                keep.append(o)
        self.opps = keep
        self.n_meas = len(meas)
        return self.opps

    def _floor(self, o):
        if o.e_hi - o.e_lo < 2.0 * self.e_floor:
            c = 0.5 * (o.e_lo + o.e_hi)
            o.e_lo, o.e_hi = c - self.e_floor, c + self.e_floor

    def _correct(self, o, m, x_us):
        ds, lo, hi, r, d, th = m
        r = max(r, self.r_min ** 2)
        z = x_us + ds
        y = z - o.x
        s = o.p11 + r
        k1 = o.p11 / s
        k2 = o.p12 / s
        o.x += k1 * y
        o.v += k2 * y
        p11, p12, p22 = o.p11, o.p12, o.p22
        o.p11 = (1.0 - k1) * p11
        o.p12 = (1.0 - k1) * p12
        o.p22 = p22 - k2 * p12
        nlo, nhi = max(o.e_lo, lo), min(o.e_hi, hi)
        if nlo > nhi:   # bound violated (lateral speed above lat_v): trust the measurement
            nlo, nhi = lo, hi
            self.n_reset += 1
        o.e_lo, o.e_hi = nlo, nhi
        self._floor(o)
        o.d = d
        o.th = th
        o.age += 1
        o.miss = 0
        o.seen = True


# --- tactics.py
G = 9.81
DT = 0.02
CAR_LEN = 4.8     # car1-ow1 length, m
CAR_W = 2.4       # car1-ow1 full width, m (body 1.8)

FREE, FOLLOW, COMMIT_L, COMMIT_R, ALONGSIDE, RETURN, ABORT = ("FREE", "FOLLOW", "COMMIT_L", "COMMIT_R", "ALONGSIDE",
                                                             "RETURN", "ABORT")


@dataclass
class TacParams:
    # ---- zone of interest / tracker
    d_int: float = 150.0      # m ahead (centre-line) that matters; nothing in [-d_back, d_int] -> transparent
    d_back: float = 8.0       # m behind (side protection only)
    acc_sd: float = 10.0      # m/s^2, tracker process noise (along track)
    lat_v: float = 0.8        # m/s, tracker lateral speed bound w.r.t. the predicted lateral motion
    lat_line: int = 1         # 1: lateral prediction follows the shape of the table line (map mode), 0: constant
    e_off: float = 5.0        # m beyond the track half-width: farther projections are ignored (other branch)
    # ---- longitudinal safety filter
    lat_m: float = 0.5        # m, lateral margin on top of the car width for the overlap test
    unc_k: float = 0.0        # extra lateral uncertainty per metre of distance
    d0: float = 4.0           # m, bumper gap kept at standstill
    rho: float = 0.15         # s, reaction time of the RSS envelope
    a_us: float = 16.0        # m/s^2, our braking assumed by the envelope
    a_o: float = 18.0         # m/s^2, the car ahead may brake this hard
    k_gap: float = 1.0        # 1/s, speed cut per metre below d0
    k_vsd: float = 1.0        # opponent speed taken as v_o - k_vsd * std(v_o)
    t_c_max: float = 2.0      # s, horizon of the "where do we reach it" overlap test
    t_now: float = 0.5        # s, within gap < d0 + t_now * v our current lateral position is tested as well
    t_now_sh: float = 0.0     # s, same while a detour is planned (the plan is checked at the catch point)
    # ---- side protection
    len_side: float = 6.5     # m, |ds| below which a car counts as beside us
    lat_keep: float = 2.8     # m, minimum centre-to-centre lateral distance to a car beside us
    gap_b: float = 0.5        # m, a car fully behind us counts as beside only if its gap to our tail is below
    t_back: float = 1.0       #    gap_b + its closing speed * t_back
    dv_sq: float = 2.0        # m/s, squeezed (no room to keep lat_keep): speed <= its speed - dv_sq
    v_spin: float = 12.0      # m/s, an opponent slower than this while we are dv_spin faster counts as
    dv_spin: float = 6.0      #      possibly spun (wider lateral extent)
    # ---- overtaking
    engage_d: float = 35.0    # m, consider a pass when the car ahead is closer
    dv_gain: float = 1.0      # m/s, the detour cap must exceed the opponent speed by this to commit
    dv_pass: float = 1.0      # m/s, want to pass: closing faster than this or the following cap binds
    sep_pass: float = 3.2     # m, lateral centre distance aimed at while passing (from the opponent interval)
    sep_min: float = 2.8      # m, below this room a side is infeasible
    t_feas: float = 1.0       # s, look-ahead of the room check along the opponent's path
    lat_pred: float = 1.5     # m/s, the opponent may drift this fast towards our side (its line is unknown)
    hyp_par: int = 0          # 1: also the hypothesis "opponent runs parallel to our line" for the detour target
    edge_m: float = 0.4       # m, the detour stays this much inside the table line bounds lo/hi
    t_tr: float = 1.6         # s, ramp length of the detour (x our speed) ...
    tr_min: float = 25.0      # m
    tr_max: float = 80.0      # m
    a_tr: float = 3.0         # m/s^2, ... at least long enough for this peak lateral acceleration of the ramp
    ret_gap: float = 4.0      # m, bumper margin ahead of the passed car before the detour ends
    clos_min: float = 1.5     # m/s, closing speed floor for the detour length
    pass_hor: float = 300.0   # m, longest detour
    lat_rate: float = 2.5     # m/s, rate limit of the detour target (the opponent interval jumps with sectors)
    lp_x: float = 0.15        # low-pass weight of the detour ends per step
    side_bonus: float = 1.0   # m of room credited to the inside of the corner where we reach the car
    t_inf: float = 2.0        # s, side infeasible this long (not alongside) -> abort
    t_commit: float = 12.0    # s, no gain of 2 m within this time -> abort
    t_abort: float = 1.0      # s, hold time of ABORT
    x_pass0: float = 200.0    # m of travel from the start before the first pass attempt (launch)
    v_pass_min: float = 12.0  # m/s, no pass attempts below this speed
    # ---- detour speed
    mu_t: float = 1.9         # lateral friction for the detour path
    df_t: float = 0.00165     # 1/m, aero downforce per mass (same meaning as the table build)
    a_brk_t: float = 16.0     # m/s^2, braking envelope for the detour cap
    f_min: float = 0.6        # floor of sqrt(1 - k delta)
    hor: float = 150.0        # m, horizon of the detour cap
    # ---- C21 overtaking lanes (used only when lane tables are given)
    lane_k: float = 0.95       # factor of the lane speed profile
    tran_k: float = 0.9       # speed factor while moving between the racing line and a lane
    k_commit: float = 0.006     # 1/m, no new pass while the line curvature over the ramp exceeds this
    sim_t: float = 9.0        # s, horizon of the forward prediction of a pass
    sim_acc: float = 8.0      # m/s^2, our acceleration in the prediction
    sim_brk: float = 18.0     # m/s^2, our braking in the prediction
    sim_hyp: float = 0.0      # share by which a predicted opponent follows the shape of the racing line (0: keeps e)
    # ---- C23 direct passing (map mode): shift to the free side at once, keep speed
    direct: int = 0           # 1: use it instead of the C17/C21 state machine
    p_sep: float = 3.0        # m, lateral centre distance aimed at while passing
    p_wn: float = 3.0         # 1/s, stiffness of the lateral move (critically damped)
    p_alat: float = 7.0       # m/s^2, lateral acceleration limit of the move
    p_look: float = 2.5       # s, react to a car we reach within this time ...
    p_dmin: float = 30.0      # m, ... or that is closer than this
    p_rate: float = 2.0       # m/s, lateral speed assumed when judging whether we get clear in time
    p_marg: float = 0.2       # s, spare time of that judgement
    p_vk: float = 1.0         # factor of the lane speed while off the line (C21 lane tables)
    p_hys: float = 2.0        # m, penalty for changing the side of the same car
    p_cross: float = 0.8      # s, closer than closing speed x this: no crossing to the other side
    p_vlat: float = 0.06      # lateral speed limit of the move as a fraction of our speed
    p_acor: float = 30.0      # m/s^2, cornering acceleration at which the move gets its floor p_amin
    p_amin: float = 0.3       # floor of the lateral-acceleration share left for moving in corners
    p_hyp: float = 1.0        # opponents follow this share of the line shape
    p_union: int = 0          # 1: keep clear of both predictions (holds lateral position / follows the line)
    p_trate: float = 8.0      # m/s, the target offset moves at most this fast
    p_stuck: float = 4.0      # s behind a car before mode 2 switches to direct passing ...
    p_near: float = 18.0      # m, ... "behind": closer than this
    p_kv: float = 0.08        # speed cut in corners when fully off the line
    # ---- sensor mode
    k_tp: float = 0.6         # steer per unit trackPos error to the passing target


BOUNDS = {
    "d0": (1.5, 8.0), "rho": (0.0, 0.6), "a_us": (8.0, 25.0), "a_o": (8.0, 30.0), "k_gap": (0.3, 3.0),
    "lat_m": (0.0, 1.5), "unc_k": (0.0, 0.05), "k_vsd": (0.0, 2.0), "t_c_max": (1.0, 5.0), "t_now": (0.0, 1.5),
    "t_now_sh": (0.0, 1.5), "len_side": (5.5, 9.0), "lat_keep": (2.7, 4.5), "dv_sq": (0.5, 6.0), "gap_b": (0.0, 3.0), "t_back": (0.0, 3.0),
    "v_spin": (5.0, 25.0), "dv_spin": (2.0, 15.0), "engage_d": (20.0, 120.0), "dv_pass": (0.0, 4.0), "dv_gain": (-2.0, 6.0),
    "sep_pass": (2.9, 5.0), "sep_min": (2.5, 3.6), "edge_m": (0.0, 1.5), "t_tr": (0.5, 2.5), "lat_rate": (0.5, 6.0), "a_tr": (2.0, 12.0),
    "ret_gap": (1.0, 15.0), "clos_min": (0.5, 5.0), "side_bonus": (0.0, 3.0), 
    "t_inf": (0.0, 2.0), "t_feas": (0.2, 3.0), "lat_pred": (0.0, 4.0), "t_commit": (3.0, 30.0), "x_pass0": (0.0, 1000.0), "v_pass_min": (5.0, 40.0),
    "mu_t": (1.4, 2.4), "a_brk_t": (8.0, 24.0), "f_min": (0.3, 0.9), "k_tp": (0.1, 2.0), "lat_v": (0.3, 6.0),
    "acc_sd": (3.0, 25.0), "p_sep": (2.4, 4.0), "p_wn": (1.5, 6.0), "p_alat": (3.0, 14.0), "p_look": (0.8, 4.0),
    "p_dmin": (10.0, 70.0), "p_rate": (1.0, 6.0), "p_marg": (0.0, 0.8), "p_vk": (0.85, 1.1), "p_hys": (0.0, 6.0),
    "p_cross": (0.2, 2.0), "p_vlat": (0.02, 0.15),
    "p_acor": (15.0, 45.0), "p_amin": (0.05, 1.0), "p_kv": (0.0, 0.25), "sim_hyp": (0.0, 1.2),
    "p_hyp": (0.0, 1.2), "p_trate": (2.0, 20.0), "p_stuck": (1.0, 12.0), "p_near": (10.0, 30.0),
}


def make_tac_params(**kw):
    names = {f.name for f in fields(TacParams)}
    bad = set(kw) - names
    if bad:
        raise KeyError("unknown tactics params: %s" % sorted(bad))
    return TacParams(**kw)


def tac_params_dict(tp):
    return asdict(tp)


def _clip(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


class TableGeom:
    """Line table access (same layout as ws_pilot/track/data/<track>.<tag>.line.json), stdlib only."""

    def __init__(self, tab):
        self.tab = tab
        self.L = float(tab["length"])
        self.step = float(tab["step"])
        self.n = len(tab["e"])
        self.half = 0.5 * float(tab["width"])
        self.has_bounds = "lo" in tab and "hi" in tab

    def _idx(self, s):
        x = (s % self.L) / self.step
        i = int(x)
        return i % self.n, x - i

    def at(self, key, s):
        i, f = self._idx(s)
        a = self.tab[key]
        return a[i] + (a[(i + 1) % self.n] - a[i]) * f

    def lo(self, s):
        return self.at("lo", s) if self.has_bounds else -self.half + 1.2

    def hi(self, s):
        return self.at("hi", s) if self.has_bounds else self.half - 1.2

    def pose(self, s):
        i, f = self._idx(s)
        j = (i + 1) % self.n
        cx, cy = self.tab["cx"], self.tab["cy"]
        h0, h1 = self.tab["hd"][i], self.tab["hd"][j]
        dh = (h1 - h0 + math.pi) % (2 * math.pi) - math.pi
        return cx[i] + (cx[j] - cx[i]) * f, cy[i] + (cy[j] - cy[i]) * f, h0 + dh * f


class _FlatGeom:
    """Sensor mode: straight track of the estimated width, line = centre."""

    def __init__(self, half, v_t):
        self.half = half
        self.v_t = v_t

    def at(self, key, s):
        if key == "v":
            return self.v_t
        return 0.0

    def lo(self, s):
        return -self.half + 1.3

    def hi(self, s):
        return self.half - 1.3


class Shift:
    """Scalar blend over the unwrapped travel x: cosine from d0 to d1 over [x0, x0 + L] plus a term that carries
    the initial slope s0 and fades out (slope-continuous re-planning). Used as the global weight of the detour."""
    __slots__ = ("x0", "L", "d0", "d1", "s0")

    def __init__(self, x0=-1e9, L=1.0, d0=0.0, d1=0.0, s0=0.0):
        self.x0, self.L, self.d0, self.d1, self.s0 = x0, L, d0, d1, s0

    def val(self, x):
        t = (x - self.x0) / self.L
        if t >= 1.0:
            return self.d1
        if t <= 0.0:
            return self.d0
        return (self.d0 + (self.d1 - self.d0) * 0.5 * (1.0 - math.cos(math.pi * t))
                + self.s0 * self.L * t * (1.0 - t) ** 2)

    def slope(self, x):
        t = (x - self.x0) / self.L
        if t >= 1.0:
            return 0.0
        if t <= 0.0:
            return self.s0
        return ((self.d1 - self.d0) * 0.5 * math.pi * math.sin(math.pi * t) / self.L
                + self.s0 * (1.0 - t) * (1.0 - 3.0 * t))

    def curv(self, x):
        t = (x - self.x0) / self.L
        if t >= 1.0 or t <= 0.0:
            return 0.0
        return ((self.d1 - self.d0) * 0.5 * math.pi ** 2 * math.cos(math.pi * t) / self.L ** 2
                + self.s0 * (6.0 * t - 4.0) / self.L)

    def idle(self, x):
        return self.d1 == 0.0 and (x - self.x0) >= self.L


def _bump(x, x1, x2, lin, lout):
    """0 before x1 - lin, cosine up to 1 at x1, 1 until x2, cosine down to 0 at x2 + lout."""
    if x <= x1 - lin or x >= x2 + lout:
        return 0.0
    if x < x1:
        return 0.5 * (1.0 - math.cos(math.pi * (x - x1 + lin) / lin))
    if x <= x2:
        return 1.0
    return 0.5 * (1.0 + math.cos(math.pi * (x - x2) / lout))


class Detour:
    """Lateral detour around one car: bump over [x1, x2] (travel coordinates) towards the side target
    e_need(s) = side * max(side * keep, side * (line(s) + c_par))."""
    __slots__ = ("x1", "x2", "lin", "lout", "side", "keep", "c_par", "lane")

    def __init__(self, x1, x2, lin, lout, side, keep, c_par, lane=None):
        self.lane = lane        # C21: TableGeom of the overtaking lane on this side (None: offset detour)
        self.x1, self.x2, self.lin, self.lout = x1, x2, lin, lout
        self.side, self.keep, self.c_par = side, keep, c_par

    def need(self, line_e):
        par = line_e + self.c_par
        return max(self.keep, par) if self.side > 0 else min(self.keep, par)


class Plan:
    def __init__(self, tac, vcap, lim_lo, lim_hi, mode, tp_tgt=None):
        self.tac = tac
        self.vcap = vcap
        self.lim_lo = lim_lo
        self.lim_hi = lim_hi
        self.mode = mode
        self.tp_tgt = tp_tgt
        self.cap_src = tac.cap_src

    def e_at(self, dx, e_base, log=False):
        t = self.tac
        e = t._detour_e(dx, e_base)
        s = t.pos + dx
        e1 = e
        # side protection: never towards a car beside us, but never pushed beyond the track bounds either
        if self.lim_hi is not None and e1 > self.lim_hi:
            e1 = max(self.lim_hi, min(e, t.geo.lo(s) + t.p.edge_m))
        if self.lim_lo is not None and e1 < self.lim_lo:
            e1 = min(self.lim_lo, max(e, t.geo.hi(s) - t.p.edge_m))
        if log and e1 != e:
            t.log_event("lat", e, e1)
        return e1

    def speed(self, v_t):
        v_t = self.tac._lane_speed(v_t)
        if self.vcap is None or self.vcap >= v_t:
            return v_t
        self.tac.n_cap += 1
        self.tac.cap_bind = True
        self.tac.log_event("vcap_" + self.cap_src, v_t, self.vcap)
        return self.vcap


class DirectPlan:
    """C23: reference line + a lateral offset that moves (critically damped) from delta/rate to target."""

    def __init__(self, tac, vcap, lim_lo, lim_hi, v):
        self.tac = tac
        self.vcap = vcap
        self.lim_lo = lim_lo
        self.lim_hi = lim_hi
        self.v = max(v, 10.0)
        self.mode = tac.mode
        self.tp_tgt = None
        self.cap_src = tac.cap_src

    def _delta(self, dx):
        t = self.tac
        w = t.p.p_wn
        tt = dx / self.v
        a = t.dl - t.dl_t
        return t.dl_t + (a + (t.dl_v + w * a) * tt) * math.exp(-w * tt)

    def e_at(self, dx, e_base, log=False):
        t = self.tac
        e = e_base + self._delta(dx)
        s = t.pos + dx
        lo, hi = t.geo.lo(s) + t.p.edge_m, t.geo.hi(s) - t.p.edge_m
        e = _clip(e, min(lo, e_base), max(hi, e_base))
        if self.lim_hi is not None and e > self.lim_hi:
            e = max(self.lim_hi, min(e, lo))
        if self.lim_lo is not None and e < self.lim_lo:
            e = min(self.lim_lo, max(e, hi))
        return e

    def speed(self, v_t):
        t = self.tac
        d = t.dl
        if t.lanes is not None and abs(d) > 0.3:   # off the line: toward the speed profile of that side's lane
            lane = t.lanes[1 if d > 0 else -1]
            span = abs(lane.at("e", t.pos) - t.geo.at("e", t.pos))
            a = _clip((abs(d) - 0.3) / max(span - 0.3, 1.5), 0.0, 1.0)
            vl = t.p.p_vk * lane.at("v", t.pos)
            if vl < v_t:
                v_t += a * (vl - v_t)
        if abs(d) > 0.3:
            k_c = max(abs(t.geo.at("k", t.pos + i)) for i in (0.0, 15.0, 30.0, 45.0))
            v_t *= 1.0 - t.p.p_kv * min(abs(d) / 3.0, 1.0) * min(k_c / 0.015, 1.0)
        if self.vcap is None or self.vcap >= v_t:
            return v_t
        t.n_cap += 1
        t.cap_bind = True
        return self.vcap


class Tactics:
    def __init__(self, params=None, table=None, log_max=200000, lanes=None):
        self.p = params if params is not None else TacParams()
        self.geo_map = TableGeom(table) if table is not None else None
        # C21: {+1: left lane table, -1: right lane table} (keys e, v, length, step, width) or None
        self.lanes = {k: TableGeom(v) for k, v in lanes.items()} if lanes else None
        self.log_max = log_max
        self.reset()

    def reset(self):
        p = self.p
        self.tracker = Tracker(acc_sd=p.acc_sd, lat_v=p.lat_v)
        self.mode = FREE
        self.tgt = None           # target opponent id
        self.side = 0             # +1 left, -1 right
        self.w = Shift()          # global weight of the detour (fade in / out)
        self.det = None           # Detour or None
        self.t_mode = 0.0         # s in the current mode
        self.x = 0.0              # our unwrapped travel
        self.pos = 0.0
        self.pos_prev = None
        self.t_prev = None
        self.vs = 0.0             # our along-track speed (centre line)
        self.step_n = 0
        self.cap_bind = False
        self.cap_src = ""
        self.n_cap = 0
        self.n_lat = 0
        self.n_pass = 0
        self.n_abort = 0
        self.n_commit = 0
        self.events = []          # (step, kind, proposed, executed)
        self.modes = []           # (step, old, new, target id, ds)
        self.geo = None
        self.line = None
        self.e_b = 0.0            # sensor mode: base lateral offset
        self.why = ""
        self.ds_best = 0.0
        self.t_best = 0.0
        self.t_bad = 0.0
        self.dbg = {}
        self.dumps = []
        self._shc = (0.0, 0.0, 0.0, 0.0)
        self.sim_time = {}
        self.dl = 0.0             # C23: lateral offset from the reference line, its rate and target
        self.dl_v = 0.0
        self.dl_t = 0.0
        self.p_side = {}          # C23: opponent id -> side we are passing on
        self.stuck = 0.0          # C23: s spent close behind a car
        self.esc = False          # C23: direct passing active (mode 2)

    dump_on = False

    # ------------------------------------------------------------------ logging
    def log_event(self, kind, prop, execd):
        if kind == "lat":
            self.n_lat += 1
        if len(self.events) < self.log_max:
            self.events.append((self.step_n, kind, round(prop, 3), round(execd, 3)))

    def _set_mode(self, m, ds=0.0):
        if m != self.mode:
            if len(self.modes) < self.log_max:
                self.modes.append((self.step_n, self.mode, m, self.tgt, round(ds, 1)))
            if m == ABORT:
                self.n_abort += 1
            if m in (COMMIT_L, COMMIT_R) and self.mode not in (COMMIT_L, COMMIT_R, ALONGSIDE):
                self.n_commit += 1
            self.mode = m
            self.t_mode = 0.0

    # ------------------------------------------------------------------ time / ego motion
    def _ego(self, s, pos, L):
        t = s.get("curLapTime", 0.0)
        dt = DT
        if self.t_prev is not None and 0.0 < t - self.t_prev < 1.0:
            dt = t - self.t_prev
        self.t_prev = t
        if self.pos_prev is not None:
            d = pos - self.pos_prev
            if L is not None:
                if d < -0.5 * L:
                    d += L
                elif d > 0.5 * L:
                    d -= L
            self.x += d
            self.vs = d / dt if dt > 0 else self.vs
        self.pos_prev = pos
        self.pos = pos
        self.step_n += 1
        self.t_mode += dt
        return dt

    # ------------------------------------------------------------------ public steps
    def step_map(self, s, pos, travel, eref, v_tab=None):
        """eref(dx) -> our reference line offset at pos + dx (table line + launch blend). Returns Plan or None."""
        g = self.geo_map
        p = self.p
        self.geo = g
        dt = self._ego(s, pos, g.L)
        e_c = s["trackPos"] * g.half
        frame = MapFrame(g, pos, e_c, s["angle"])
        meas = Tracker.measure(s.get("opponents", []), frame, e_max=g.half + p.e_off)
        line = lambda dx: g.at("e", pos + dx)   # noqa: E731  (opponents follow the table line, no launch blend)
        self.line = line
        self.tracker.update(meas, self.x, dt, self.vs, line if p.lat_line > 0 else None)
        v = s["speedX"] / 3.6
        if p.direct == 1 and self.x >= p.x_pass0:    # the launch keeps the cautious C17 logic
            return self._direct(e_c, eref, v, dt)
        if p.direct == 2:                            # C17 normally, direct passing once we are stuck behind a car
            behind = any(0.5 < o.x - self.x < p.p_near for o in self.tracker.opps)
            self.stuck = self.stuck + dt if behind else max(0.0, self.stuck - 2.0 * dt)
            if not self.esc and self.stuck > p.p_stuck and self.x >= p.x_pass0:
                self.esc = True
                self.dl = self._path(0.0, eref) - eref(0.0)
                self.dl_v, self.dl_t = 0.0, self.dl
                self.det, self.w, self.tgt = None, Shift(), None
            if self.esc:
                plan = self._direct(e_c, eref, v, dt)
                if plan is not None:
                    return plan
                self.esc, self.stuck = False, 0.0
        return self._plan(s, e_c, eref, line, v)

    def step_sensor(self, s, half, v_t):
        """Sensor mode (no map): flat track frame, line = centre, our base = current lateral offset."""
        g = _FlatGeom(half, v_t)
        self.geo = g
        v = s["speedX"] / 3.6
        dt = self._ego(s, 0.0, None)
        self.vs = v * math.cos(s["angle"])
        self.x += self.vs * dt
        e_c = s["trackPos"] * half
        frame = AxisFrame(e_c, s["angle"])
        meas = Tracker.measure(s.get("opponents", []), frame, e_max=half + self.p.e_off)
        self.tracker.update(meas, self.x, dt, self.vs, None)
        if self._idle():
            self.e_b = e_c
        base = self.e_b
        self.line = lambda dx: base
        plan = self._plan(s, e_c, lambda dx: base, self.line, v)
        if plan is not None and not self._idle():
            plan.tp_tgt = plan.e_at(min(max(v * 0.5, 8.0), 30.0), base) / half
        return plan

    def _idle(self):
        return self.det is None or self.w.idle(self.x)

    # ------------------------------------------------------------------ detour path
    def _detour_e(self, dx, e_base):
        d = self.det
        if d is None:
            return e_base
        xx = self.x + dx
        w = self.w.val(xx)
        if w == 0.0:
            return e_base
        b = _bump(xx, d.x1, d.x2, d.lin, d.lout)
        if b == 0.0:
            return e_base
        s = self.pos + dx
        if d.lane is not None:
            return e_base + w * b * (d.lane.at("e", s) - e_base)
        tgt = d.need(self.line(dx))
        lo, hi = self.geo.lo(s) + self.p.edge_m, self.geo.hi(s) - self.p.edge_m
        tgt = _clip(tgt, min(lo, e_base), max(hi, e_base))
        # only ever move away from the car: where our line already is beyond the target, keep the line
        tgt = max(tgt, e_base) if d.side > 0 else min(tgt, e_base)
        return e_base + w * b * (tgt - e_base)

    def _lane_speed(self, v_t):
        """C21: target speed while on (or moving to / from) an overtaking lane: the trained lane speed when fully on
        it, the lower of the two during the transition."""
        d = self.det
        if d is None or d.lane is None or self.geo is not self.geo_map:
            return v_t
        a = self.w.val(self.x)
        if a != 0.0:
            a *= _bump(self.x, d.x1, d.x2, d.lin, d.lout)
        if a <= 0.0:
            return v_t
        vl = self.p.lane_k * d.lane.at("v", self.pos)
        return vl if a >= 0.9 else self.p.tran_k * min(v_t, vl)

    def _sim_pass(self, o, side, v, eref, ramp):
        """C21 forward prediction: we move to the lane on `side` over `ramp` metres and drive its speed profile,
        every opponent keeps its lateral position and its speed relative to the table speed profile. Returns
        (time, our travel) at which we are ret_gap ahead of o without having come within sep_min of any car, or
        None."""
        p = self.p
        g = self.geo
        lane = self.lanes[side]
        a0 = 0.0
        d0 = self.det
        if d0 is not None and d0.side == side and d0.lane is not None:   # already (partly) there
            a0 = self.w.val(self.x) * _bump(self.x, d0.x1, d0.x2, d0.lin, d0.lout)
        cars = []
        for q in self.tracker.opps:
            ds = q.x - self.x
            if -p.len_side - 4.0 < ds < p.d_int:
                sq = self.pos + ds
                cars.append([q, ds, max(q.v, 0.0) / max(g.at("v", sq), 10.0), g.at("e", sq)])
        xs, vs, t, dt = 0.0, max(v, 1.0), 0.0, 0.1
        e_now = eref(0.0)
        while t < p.sim_t:
            t += dt
            f = 1.0 if xs >= ramp else 0.5 * (1.0 - math.cos(math.pi * xs / ramp))
            a = a0 + (1.0 - a0) * f
            s = self.pos + xs
            v_l = lane.at("v", s)
            v_r = g.at("v", s)
            v_tg = p.lane_k * v_l if a >= 0.9 else min(p.lane_k * v_l, v_r)
            vs += _clip(v_tg - vs, -p.sim_brk * dt, p.sim_acc * dt)
            xs += vs * dt
            base = eref(xs) if xs < p.hor else g.at("e", self.pos + xs)
            f = 1.0 if xs >= ramp else 0.5 * (1.0 - math.cos(math.pi * xs / ramp))
            us = base + (a0 + (1.0 - a0) * f) * (lane.at("e", self.pos + xs) - base)
            done = False
            for c in cars:
                q = c[0]
                c[1] += c[2] * g.at("v", self.pos + c[1]) * dt
                rel = c[1] - xs
                if abs(rel) < CAR_LEN + 0.8:
                    qe = q.e
                    if p.sim_hyp:   # C24: the car follows its racing line, assumed shaped like ours
                        qe = _clip(qe + p.sim_hyp * (g.at("e", self.pos + c[1]) - c[3]), 1.0 - g.half, g.half - 1.0)
                    need = p.sep_min if q is o else p.sep_min - 0.3
                    # a car that is already beside us only has to be kept away from, not by more than we are now
                    if abs(c[1] - xs) < p.len_side and t < 0.5:
                        need = min(need, abs(e_now - q.e))
                    if abs(us - qe) < need:
                        return None
                if q is o and rel < -(CAR_LEN + p.ret_gap):
                    done = True
            if done:
                return t, xs
        return None

    def _path(self, dx, eref):
        return self._detour_e(dx, eref(dx))

    def _cand_cap(self, det, eref):
        """Detour cap of a candidate detour (full weight)."""
        sd, sw = self.det, self.w
        self.det, self.w = det, Shift(-1e9, 1.0, 1.0, 1.0, 0.0)
        try:
            return self._detour_cap(eref, True)
        finally:
            self.det, self.w = sd, sw

    def _detour_cap(self, eref, force=False):
        """Speed cap on the detour path: curvature k/(1 - k d) + d'' (d = path - our line, d'' by finite differences
        on a 3 m grid), grip mu_t (g + df v^2), braking envelope a_brk_t."""
        p = self.p
        g = self.geo
        if not force and self._idle():
            return None
        if self.det is not None and self.det.lane is not None:   # lane speeds come from _lane_speed
            return None
        h = 3.0
        n = int(p.hor / h) + 2
        dd = [self._path(i * h - h, eref) - eref(i * h - h) for i in range(n + 1)]   # index i <-> dx = (i-1) h
        best = None
        for i in range(1, n):
            dx = (i - 1) * h
            d = dd[i]
            d2 = (dd[i + 1] - 2.0 * d + dd[i - 1]) / (h * h)
            if d == 0.0 and d2 == 0.0:
                continue
            s = self.pos + dx
            k = g.at("k", s)
            f = 1.0 - k * d
            vf = g.at("v", s) * math.sqrt(_clip(f, p.f_min ** 2, 1.0))
            kp = abs(k / max(f, 0.2) + d2)
            den = kp - p.mu_t * p.df_t
            if den > 1e-6:
                vf = min(vf, math.sqrt(p.mu_t * G / den))
            c = math.sqrt(vf * vf + 2.0 * p.a_brk_t * dx)
            if best is None or c < best:
                best = c
                self._shc = (dx, d, d2, k)
        if self.dump_on and not force and abs(self._shc[2]) > 0.012 and len(self.dumps) < 30:
            dt_ = self.det
            self.dumps.append({"step": self.step_n, "x": self.x, "det": [dt_.x1, dt_.x2, dt_.lin, dt_.lout, dt_.side,
                               dt_.keep], "w": self.w.val(self.x),
                               "rows": [(round(i * h - h, 1), round(self._path(i * h - h, eref), 3),
                                         round(eref(i * h - h), 3), round(self.geo.lo(self.pos + i * h - h), 2),
                                         round(self.geo.hi(self.pos + i * h - h), 2)) for i in range(0, n + 1, 1)]})
        return best

    def _ramp(self, D, v):
        p = self.p
        L = _clip(v * p.t_tr, p.tr_min, p.tr_max)
        return min(max(L, math.sqrt(4.935 * abs(D) * v * v / p.a_tr)), 200.0)

    def _detour_for(self, o, side, v, eref, line, x1=None):
        """Detour around o on `side`: rises from now over one ramp (x1 given: keep that start of the plateau),
        plateau until x2 = where we are ret_gap ahead of o at the current closing speed. Returns (Detour, room):
        room = smallest reachable centre distance from o's conservative edge (our centre at the line bound) over the
        next feasibility window (o keeps its lateral position or runs parallel to our line; conservative union)."""
        p = self.p
        g = self.geo
        ds = o.x - self.x
        if self.lanes is not None and g is self.geo_map:
            return self._lane_detour(o, side, v, eref, x1)
        v_o = max(o.v, 0.0)
        clos = max(self.vs - v_o, p.clos_min)
        t2 = max(ds + CAR_LEN + p.ret_gap, 0.0) / clos
        dx2 = min(ds + CAR_LEN + p.ret_gap + v_o * t2, p.pass_hor)
        u = o.e_unc + self._spun_w(o)
        if side > 0:
            keep, c_par = o.e + u + p.sep_pass, o.e + u - line(ds) + p.sep_pass
        else:
            keep, c_par = o.e - u - p.sep_pass, o.e - u - line(ds) - p.sep_pass
        if p.hyp_par <= 0:
            c_par = -1e9 if side > 0 else 1e9   # parallel hypothesis off: need() = keep
        det_tmp = Detour(0.0, 0.0, 1.0, 1.0, side, keep, c_par)
        # room over the near future of o: it may drift towards our side at lat_pred (its line is unknown)
        room = 1e9
        t_w = _clip(p.t_feas, 0.2, 5.0)
        dx_end = min(dx2, max(ds, 0.0) + CAR_LEN + v_o * t_w)
        dx = max(ds - CAR_LEN, 0.0)
        while True:
            s = self.pos + dx
            tt = max(dx - ds, 0.0) / max(v_o, 5.0)
            need = det_tmp.need(line(dx)) - side * (p.sep_pass - p.lat_pred * tt)   # o's edge on our side
            if side > 0:
                r = g.hi(s) - p.edge_m - need
            else:
                r = need - (g.lo(s) + p.edge_m)
            room = min(room, r)
            if dx >= dx_end:
                break
            dx = min(dx + 5.0, dx_end)
        for o2 in self.tracker.opps:   # a car (nearly) alongside o or beside us blocks the lane; cars farther ahead
            if o2 is o:                  # are handled by the following filter / the next pass
                continue
            ds2 = o2.x - self.x
            if abs(ds2 - ds) < CAR_LEN + p.ret_gap + 2.0 or abs(ds2) < p.len_side:
                d_lat = (o2.e - o.e) * side
                if d_lat > 0.6 * CAR_W:   # we must fit between o and o2: half of their centre gap
                    room = min(room, 0.5 * (d_lat - o2.e_unc - u))
        if x1 is None:
            D = abs(det_tmp.need(line(max(ds, 0.0))) - eref(0.0))
            L = self._ramp(D, v)
            x1 = self.x + L
        L = max(x1 - self.x, 1.0) if self.det is None or self.det.side != side else self.det.lin
        x2 = max(self.x + dx2, x1)
        det = Detour(x1, x2, L, self._ramp(abs(det_tmp.need(line(dx2)) - eref(min(dx2, p.hor))), v), side, keep,
                     c_par)
        return det, room

    def _lane_detour(self, o, side, v, eref, x1):
        """_detour_for with a lane table: "room" is large if the prediction completes the pass, else negative."""
        lane = self.lanes[side]
        same = self.det is not None and self.det.side == side
        D = lane.at("e", self.pos) - eref(0.0)
        L = self.det.lin if same else self._ramp(D, v)
        if x1 is None:
            x1 = self.x + L
        r = None
        if same or self.p.k_commit >= 1.0 or max(abs(self.geo.at("k", self.pos + i)) for i in range(0, int(L) + 1, 5)) < self.p.k_commit:
            r = self._sim_pass(o, side, v, eref, max(x1 - self.x, 1.0))
        if r is None:
            x2 = self.det.x2 if same else x1
            return Detour(x1, x2, L, L, side, 0.0, 0.0, lane), -1.0
        t, xs = r
        lout = self._ramp(lane.at("e", self.pos + xs) - eref(min(xs, self.p.hor)), v)
        self.sim_time[side] = t
        return Detour(x1, max(self.x + xs, x1), L, lout, side, 0.0, 0.0, lane), 100.0 - t

    # ------------------------------------------------------------------ core
    def _spun_w(self, o):
        """Extra lateral half-extent of an opponent that is (nearly) stopped while we are much faster: it may be
        spinning / sideways, so its corners reach up to half a car length sideways instead of half a width."""
        p = self.p
        if o.v < p.v_spin and self.vs > o.v + p.dv_spin:
            return 0.5 * (CAR_LEN - CAR_W)
        return 0.0

    def _opp_e(self, o, ds, t, h):
        """Lateral position of an opponent (now ds ahead) after t s: it follows the shape of the line by the share h."""
        if h == 0.0:
            return o.e
        g = self.geo
        s = self.pos + ds
        return o.e + h * (g.at("e", s + max(o.v, 0.0) * t) - g.at("e", s))

    def _direct(self, e_c, eref, v, dt):
        """C23: pick the free lateral position next to the cars we are about to reach and go there at once."""
        p = self.p
        g = self.geo
        self.cap_src = ""
        self.cap_bind = False
        sep = max(p.p_sep, CAR_W + 0.3)
        near = []                                    # (ds, opp, closing speed)
        for o in self.tracker.opps:
            ds = o.x - self.x
            clos = self.vs - o.v
            if -CAR_LEN - 1.0 < ds < p.len_side + 1.0 or (ds > 0 and clos > -1.0 and
                                                          ds - CAR_LEN < max(p.p_dmin, clos * p.p_look)):
                near.append((ds, o, clos))
        near.sort(key=lambda a: a[0])
        tgt, first, blocked = 0.0, None, False
        if near:
            front = [a for a in near if a[0] > p.len_side]
            lim = front[0][0] + 25.0 if front else p.len_side + 1.0
            group = [a for a in near if a[0] <= lim]
            ds0, o0, c0 = front[0] if front else group[-1]
            first = o0
            # forbidden offsets (relative to our reference line) over the stretch where we are next to each car: the
            # car keeps its lateral position while our line moves across the track
            bars, lo_d, hi_d = [], -1e9, 1e9
            beside_lo, beside_hi = -1e9, 1e9
            for ds, o, clos in group:
                c = max(clos, 3.0)
                t_in = _clip((ds - CAR_LEN) / c, 0.0, 2.0)
                t_out = _clip((ds + CAR_LEN) / c, t_in + 0.1, t_in + 1.5)
                half = sep + 0.5 * o.e_unc
                lows, highs = [], []
                for tt in (t_in, 0.5 * (t_in + t_out), t_out):
                    dx = max(self.vs, 0.0) * tt
                    base = eref(dx)
                    hs = (0.0, p.p_hyp) if p.p_union else (p.p_hyp,)
                    for h in hs:
                        oe = self._opp_e(o, ds, tt, h)
                        lows.append(oe - half - base)
                        highs.append(oe + half - base)
                    lo_d = max(lo_d, min(g.lo(self.pos + dx) + p.edge_m - base, 0.0))
                    hi_d = min(hi_d, max(g.hi(self.pos + dx) - p.edge_m - base, 0.0))
                lo_b, hi_b = min(lows), max(highs)
                # too close to cross behind it: the side is the one we are already on
                lat = e_c - o.e
                if ds - CAR_LEN < max(clos, 0.0) * p.p_cross + 2.0 and abs(lat) > 0.8:
                    if lat > 0:
                        lo_b = -1e9
                    else:
                        hi_b = 1e9
                bars.append((lo_b, hi_b))
            cands = [0.0]
            for a, b in bars:
                if a > -1e8:
                    cands.append(a)
                if b < 1e8:
                    cands.append(b)
            free = [c for c in cands if lo_d - 1e-6 <= c <= hi_d + 1e-6 and
                    all(c <= a + 0.05 or c >= b - 0.05 for a, b in bars)]
            prev = self.p_side.get(o0.id, 0)
            e0 = eref(0.0)

            def cost(c):
                side = 1 if e0 + c > o0.e else -1
                return abs(c) + 0.5 * abs(c - self.dl_t) + (p.p_hys if prev and side != prev else 0.0)
            if free:
                tgt = min(free, key=cost)
            else:                                    # both sides closed: line up in the wider one and follow
                blocked = True
                tgt = lo_d if o0.e - (g.lo(self.pos)) > g.hi(self.pos) - o0.e else hi_d
            if abs(tgt) > 0.3:
                self.p_side[o0.id] = 1 if e0 + tgt > o0.e else -1
        # lateral offset dynamics
        rt = p.p_trate * dt
        self.dl_t += _clip(tgt - self.dl_t, -rt, rt)
        tgt = self.dl_t
        acc = p.p_wn * p.p_wn * (tgt - self.dl) - 2.0 * p.p_wn * self.dl_v
        k_c = max(abs(g.at("k", self.pos + i)) for i in (0.0, 10.0, 20.0, 35.0))
        al = p.p_alat * _clip(1.0 - v * v * k_c / p.p_acor, p.p_amin, 1.0)
        self.dl_v += _clip(acc, -al, al) * dt
        r = max(0.5, p.p_vlat * max(v, 0.0))         # slow cars cannot move sideways quickly (launch)
        self.dl_v = _clip(self.dl_v, -r, r)
        self.dl += self.dl_v * dt
        if not near and abs(self.dl) < 0.05 and abs(self.dl_v) < 0.05:
            self.dl = self.dl_v = 0.0
            self._set_mode(FREE)
            self.dbg = {}
            return None
        # following cap: only for a car we are still behind and cannot get clear of in time
        vcap = None
        lim_lo, lim_hi = None, None
        f_us = _clip(1.0 - g.at("k", self.pos) * e_c, 0.7, 1.3)
        for ds, o, clos in near:
            lat = e_c - o.e
            if ds > CAR_LEN:
                gap = ds - CAR_LEN
                wid = CAR_W + p.lat_m
                tm = min(gap / max(clos, 0.5), 2.0)          # where shall we be when we reach it?
                dx = max(self.vs, 0.0) * tm
                us = eref(dx) + DirectPlan(self, None, None, None, v)._delta(dx)
                ov = clos > -0.5 and abs(us - self._opp_e(o, ds, tm, p.p_hyp)) < wid
                if not ov:                                   # close behind: where we are now counts too
                    ov = abs(lat) < wid and gap < p.d0 + p.p_marg * v
                if not ov and not (blocked and abs(lat) < wid):
                    continue
                v_o = max(o.v - p.k_vsd * o.v_sd, 0.0)
                if gap >= p.d0:
                    rhs = gap - p.d0 + v_o * v_o / (2.0 * p.a_o)
                    cap = p.a_us * (-p.rho + math.sqrt(p.rho * p.rho + 2.0 * rhs / p.a_us))
                else:
                    cap = max(0.0, v_o - p.k_gap * (p.d0 - gap))
                cap *= f_us
                if vcap is None or cap < vcap:
                    vcap, self.cap_src = cap, "fol"
            elif abs(ds) < p.len_side and abs(lat) >= 0.6 * CAR_W:   # beside us: keep the distance
                if o.e > e_c:
                    h = o.e_lo - p.lat_keep
                    lim_hi = h if lim_hi is None else min(lim_hi, h)
                else:
                    low = o.e_hi + p.lat_keep
                    lim_lo = low if lim_lo is None else max(lim_lo, low)
        if lim_lo is not None and lim_hi is not None and lim_lo > lim_hi:
            lim_lo = lim_hi = 0.5 * (lim_lo + lim_hi)
        self._set_mode(FOLLOW if vcap is not None else
                       (COMMIT_L if self.dl > 0.3 else COMMIT_R if self.dl < -0.3 else FREE))
        self.dbg = {"mode": self.mode, "delta": self.dl, "vcap": vcap}
        if first is not None:
            self.dbg["ds"] = first.x - self.x
        return DirectPlan(self, vcap, lim_lo, lim_hi, v)

    def _plan(self, s, e_c, eref, line, v):
        p = self.p
        g = self.geo
        opps = [o for o in self.tracker.opps if -p.d_back - CAR_LEN < (o.x - self.x) < p.d_int]
        if not opps and self.mode == FREE and self._idle():
            self.cap_bind = False
            self.det = None
            self.dbg = {}
            return None
        self.cap_src = ""
        path = lambda dx: self._path(dx, eref)   # noqa: E731
        shifted = not self._idle() and self.w.d1 > 0.0
        f_us = _clip(1.0 - g.at("k", self.pos) * e_c, 0.7, 1.3)   # our metric speed per centre-line s-rate
        # ---- longitudinal following filter
        vcap, ahead = None, []
        for o in opps:
            ds = o.x - self.x
            if ds <= 0.5:
                continue
            gap = ds - CAR_LEN
            v_o = o.v - p.k_vsd * o.v_sd
            clos = self.vs - v_o
            t_c = p.t_c_max if clos <= 0.1 else min(p.t_c_max, max(gap, 0.0) / clos)
            dx_e = min(ds + max(v_o, 0.0) * t_c, p.hor)
            # where is it when we get there? keep-lateral hypothesis (its line is unknown); on our own line also
            # the line-parallel one (a car on a different line converging towards ours is caught by either)
            e_p = path(dx_e)
            u = o.e_unc + p.unc_k * o.d + self._spun_w(o)
            sep = abs(e_p - o.e)
            if not shifted:
                sep = min(sep, abs(e_p - (line(dx_e) + o.e - line(ds))))
            ov = sep < CAR_W + p.lat_m + u
            t_now = p.t_now_sh if shifted else p.t_now
            if not ov and gap < p.d0 + p.rho * v + t_now * v:   # close: our actual lateral position counts too
                ov = abs(e_c - o.e) < CAR_W + p.lat_m + u
            if not ov:
                continue
            v_os = max(v_o, 0.0)
            if gap >= p.d0:
                rhs = gap - p.d0 + v_os * v_os / (2.0 * p.a_o)
                cap = p.a_us * (-p.rho + math.sqrt(p.rho * p.rho + 2.0 * rhs / p.a_us))
                cap = f_us * max(cap, 0.0)
            else:
                cap = f_us * max(0.0, v_os - p.k_gap * (p.d0 - gap))
            ahead.append((ds, o, self.vs - o.v, cap))
            if vcap is None or cap < vcap:
                vcap = cap
                self.cap_src = "fol"
        ahead.sort(key=lambda a: a[0])
        # ---- side protection
        lim_lo, lim_hi = None, None
        b_lo, b_hi = g.lo(self.pos) + p.edge_m, g.hi(self.pos) - p.edge_m
        for o in opps:
            ds = o.x - self.x
            if abs(ds) >= p.len_side or abs(o.e - e_c) < 0.6 * CAR_W:
                continue
            if ds < -CAR_LEN and -ds - CAR_LEN > p.gap_b + max(0.0, o.v - self.vs) * p.t_back:
                continue   # fully behind us and not about to reach our tail: we may take our line in front of it
            keep = p.lat_keep + self._spun_w(o)
            if o.e > e_c:
                h = o.e_lo - keep
                lim_hi = h if lim_hi is None else min(lim_hi, h)
                short = h < min(e_c, b_lo)
            else:
                lo = o.e_hi + keep
                lim_lo = lo if lim_lo is None else max(lim_lo, lo)
                short = lo > max(e_c, b_hi)
            if short and ds > -1.0:   # no room to keep the distance (track edge): drop behind it
                vq = f_us * max(0.0, o.v - p.dv_sq)
                if vcap is None or vq < vcap:
                    vcap, self.cap_src = vq, "sq"
        if lim_lo is not None and lim_hi is not None and lim_lo > lim_hi:   # squeezed: middle, drop back
            m = 0.5 * (lim_lo + lim_hi)
            lim_lo = lim_hi = m
            near = min((o for o in opps if abs(o.x - self.x) < p.len_side), key=lambda o: abs(o.x - self.x))
            vq = f_us * max(0.0, near.v - p.dv_sq)
            if vcap is None or vq < vcap:
                vcap, self.cap_src = vq, "sq"
        # ---- state machine
        self._decide(opps, ahead, e_c, eref, line, v)
        # ---- speed on the detour
        vsh = self._detour_cap(eref)
        if vsh is not None and (vcap is None or vsh < vcap):
            vcap, self.cap_src = vsh, "sh"
            self.why += " sh@%.0f d=%.2f d2=%.4f k=%.4f" % self._shc
        self.cap_bind = False
        self.dbg = {"mode": self.mode, "tgt": self.tgt, "n_opp": len(opps), "delta": self._path(0.0, eref) - eref(0.0),
                    "vcap": vcap, "why": self.why}
        if opps:
            o = min(opps, key=lambda q: abs(q.x - self.x))
            self.dbg.update(nid=o.id, nds=o.x - self.x, nlo=o.e_lo, nhi=o.e_hi, nv=o.v, lim=(lim_lo, lim_hi))
        if ahead:
            o = ahead[0][1]
            self.dbg.update(ds=o.x - self.x, elo=o.e_lo, ehi=o.e_hi, vo=o.v, vsd=o.v_sd, oid=o.id, ec=e_c)
        return Plan(self, vcap, lim_lo, lim_hi, self.mode)

    # ------------------------------------------------------------------ decisions
    def _fade(self, target, v, eref=None):
        """Global detour weight -> target. Fade in from idle is a step (the bump itself starts at zero here);
        otherwise a cosine over a ramp long enough for the largest detour offset ahead (lateral accel a_tr)."""
        if target == self.w.d1:
            return
        x = self.x
        if target > 0.0 and self._idle():
            self.w = Shift(-1e9, 1.0, target, target, 0.0)
            return
        D = 0.0
        if self.det is not None and eref is not None:
            for i in range(0, 21):
                dx = 10.0 * i
                D = max(D, abs(self._path(dx, eref) - eref(dx)))
        self.w = Shift(x, self._ramp(D, v), self.w.val(x), target, self.w.slope(x))

    def _set_det(self, det):
        """Low-pass the detour ends (the closing speed estimate jitters) and keep the ramps."""
        if self.det is None or self.det.side != det.side:
            self.det = det
            return
        a = self.p.lp_x
        o = self.det
        det.x1 = o.x1
        r = self.p.lat_rate * DT
        det.keep = o.keep + _clip(det.keep - o.keep, -r, r)
        det.x2 = o.x2 + a * (det.x2 - o.x2)
        det.lin = o.lin + a * (det.lin - o.lin)
        det.lout = o.lout + a * (det.lout - o.lout)
        self.det = det

    def _choose(self, o, v, eref, line, only=0):
        """Best feasible side for a detour around o: (score, side, Detour, room) or None."""
        p = self.p
        best = None
        ds = o.x - self.x
        k1 = self.geo.at("k", self.pos + max(ds, 0.0))
        diag = []
        for side in (1, -1):
            if only and side != only:
                continue
            x1 = self.det.x1 if (only and self.det is not None and self.det.side == side) else None
            det, room = self._detour_for(o, side, v, eref, line, x1)
            if room < p.sep_min:
                diag.append("%s:r%.1f" % ("L" if side > 0 else "R", room))
                continue
            c = None if det.lane is not None else self._cand_cap(det, eref)
            if c is not None and c < o.v + p.dv_gain:   # the detour itself would not be faster than the car
                diag.append("%s:c%.0f/%.0f" % ("L" if side > 0 else "R", c, o.v))
                continue
            score = room + (p.side_bonus if k1 * side > 0.002 and det.lane is None else 0.0)
            if best is None or score > best[0]:
                best = (score, side, det, room)
        self.why = " ".join(diag)
        return best

    def _decide(self, opps, ahead, e_c, eref, line, v):
        p = self.p
        byid = {o.id: o for o in opps}
        tgt = byid.get(self.tgt) if self.tgt is not None else None
        first = ahead[0] if ahead else None   # nearest car ahead overlapping our planned path
        m = self.mode
        self.why = ""
        if m == FREE:
            if first is not None and first[0] < p.engage_d:
                self.tgt = first[1].id
                self._set_mode(FOLLOW, first[0])
                m = FOLLOW
                tgt = first[1]
            else:
                if not self._idle():
                    self._fade(0.0, v, eref)
                return
        if m == FOLLOW:
            if first is None or first[0] > p.engage_d + 20.0:
                self.tgt = None
                self._set_mode(FREE)
                self._fade(0.0, v, eref)
                return
            o = first[1]
            self.tgt = o.id
            want = first[2] > p.dv_pass or self.cap_bind
            if not want:
                self.why = "nowant"
            if want and self.x > p.x_pass0 and v > p.v_pass_min and self._idle():
                best = self._choose(o, v, eref, line)
                if best is not None:
                    self.side = best[1]
                    self.det = None
                    self._set_det(best[2])
                    self.ds_best, self.t_best, self.t_bad = first[0], 0.0, 0.0
                    self._set_mode(COMMIT_L if self.side > 0 else COMMIT_R, first[0])
                    self._fade(1.0, v, eref)
            return
        if m in (COMMIT_L, COMMIT_R, ALONGSIDE):
            if tgt is None:
                self._set_mode(RETURN)
                self._fade(0.0, v, eref)
                return
            ds = tgt.x - self.x
            if ds < -(CAR_LEN + p.ret_gap):   # passed
                self.n_pass += 1
                nxt = first if (first is not None and first[1] is not tgt and first[0] < p.engage_d) else None
                if nxt is not None:
                    best = self._choose(nxt[1], v, eref, line, self.side)
                    if best is not None:
                        self.tgt = nxt[1].id
                        self.side = best[1]
                        self._set_det(best[2])
                        self.ds_best, self.t_best, self.t_bad = nxt[0], 0.0, 0.0
                        self._set_mode(COMMIT_L if self.side > 0 else COMMIT_R, nxt[0])
                        self._fade(1.0, v, eref)
                        return
                self.tgt = None
                self._set_mode(RETURN, ds)
                self._fade(0.0, v, eref)
                return
            x1 = self.det.x1 if (self.det is not None and self.det.side == self.side) else None
            det, room = self._detour_for(tgt, self.side, v, eref, line, x1)
            alongside = ds < CAR_LEN + 2.0
            self.why = "room=%.2f" % room
            ok = room >= p.sep_min
            self.t_bad = 0.0 if ok else self.t_bad + DT
            self.t_best += DT
            if ds < self.ds_best - 2.0:
                self.ds_best, self.t_best = ds, 0.0
            if not alongside:
                if self.t_bad > p.t_inf or self.t_best > p.t_commit or ds > p.engage_d + 30.0:
                    self._set_mode(ABORT, ds)
                    self._fade(0.0, v, eref)
                    return
            self._set_det(det)
            if alongside and m != ALONGSIDE and abs(e_c - tgt.e) - tgt.e_unc >= CAR_W:
                self._set_mode(ALONGSIDE, ds)
            elif not alongside and m == ALONGSIDE:
                self._set_mode(COMMIT_L if self.side > 0 else COMMIT_R, ds)
            return
        if m == ABORT:
            if self.t_mode > p.t_abort and self._idle():
                self._set_mode(FOLLOW if first is not None else FREE)
            return
        if m == RETURN:
            if first is not None and first[0] < p.engage_d:
                self.tgt = first[1].id
                self._set_mode(FOLLOW, first[0])
                return
            if self._idle():
                self._set_mode(FREE)
            return


# --- overtaking lanes (C21): line offset mm / target speed mm/s, packed like CORKSCREW_E / V
CORKSCREW_LANE_L_E= (
    "2196 85 84 73 72 63 59 52 49 41 40 30 30 20 19 11 11 2 1 -6 -8 -15 -16 -23 -24 -30 -31 -38 -39 -49 -52 -62 -64 -69 -69 "
    "-67 -68 -63 -65 -60 -59 -55 -54 -50 -2 0 0 0 0 0 0 0 0 0 0 0 0 -7 -23 -20 -21 -7 51 55 59 64 64 68 69 70 70 71 70 69 "
    "67 67 62 60 57 51 48 42 37 32 32 29 28 26 25 23 21 19 16 15 13 10 8 6 4 1 -1 -4 -6 -9 -11 -13 -16 -19 -22 -24 -27 -34 "
    "-40 -45 -51 -55 -58 -63 -65 -69 -70 -72 -73 -74 -75 -74 -73 -73 -70 -69 -66 -63 -60 -55 -51 -46 -41 -35 -29 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 1 0 2 2 5 4 7 8 11 11 15 16 20 21 27 26 33 33 41 53 84 86 95 97 105 107 116 116 126 125 134 134 132 "
    "130 57 0 0 0 0 0 0 0 4 45 35 35 24 25 14 14 3 4 -7 -7 -18 -17 -29 -28 -40 -39 -18 0 0 0 0 0 0 0 0 -167 -177 -186 -183 "
    "-190 -185 -190 -184 -186 -32 0 0 0 0 0 -12 -37 -31 -31 -25 -26 -20 -21 -16 -16 -12 -12 -9 -8 -6 -6 -4 -3 -2 -2 0 -1 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 10 20 14 9 5 1 -3 -5 -7 -10 -10 -12 -12 0 0 0 0 0 0 0 0 0 0 0 22 31 38 47 57 65 73 79 86 "
    "90 94 98 100 101 102 102 101 98 96 92 87 81 75 68 60 37 0 0 0 0 0 0 0 0 -47 -61 -69 -76 -83 -88 -93 -97 -100 -102 -103 "
    "-104 -104 -102 -100 -98 -93 -89 -84 -77 -70 -62 -54 -24 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 22 96 107 110 124 126 140 142 157 157 174 171 189 185 204 197 109 0 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 "
    "30 30 30 30 30 30 30 30 30 -6 -92 -85 -91 -83 -85 -80 -88 -89 -96 -98 -103 -104 -110 -108 -114 -112 -117 -114 -118 "
    "-114 -116 -114 -114 -110 -111 -105 -104 -79 0 0 0 0 0 0 0 -32 -89 -88 -46 -45 8 8 63 80 206 208 220 219 202 200 186 "
    "182 167 164 148 143 127 121 105 97 36 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 -30 -30 -30 -30 -30 -30 -30 -30 "
    "-30 -30 -30 -30 -30 -30 -30 -69 -84 -94 -95 -105 -107 -115 -115 -125 -124 -133 -134 -141 -141 -149 -147 -145 -144 -121 "
    "-119 -98 -95 -76 -72 -55 -39 -22 -21 -13 -12 -5 -5 0 0 4 3 6 7 8 9 10 10 11 11 12 11 10 11 10 9 7 8 5 4 2 1 -3 -4 -8 "
    "-8 -15 -14 -22 -21 -22 -22 -11 -12 -3 -4 3 2 8 8 12 12 17 16 20 20 22 23 25 26 27 28 29 2 0 0 0 0 0 0 0 0 0 0 0 0 0 70 "
    "87 81 74 73 73 70 70 68 67 65 63 64 60 59 57 56 53 51 49 48 44 43 39 38 36 33 30 26 25 23 17 10 5 -1 -6 -10 -14 -17 "
    "-21 -22 -25 -24 -27 -26 -26 -25 -24 -21 -19 -16 -12 -8 -4 3 8 13 22 28 37 45 52 58 64 70 74 78 82 83 86 86 71 16 12 13 "
    "8 9 5 6 2 2 -1 -1 -5 -6 -11 -12 -19 -19 -28 -28 -39 -38 -50 -45 0 0 0 -102 -149 -150 -166 -165 -181 -181 -196 -194 "
    "-192 -189 -158 -87 0 0 0 0 -50 -55 -41 -40 -27 -27 -17 -17 -9 -9 -4 -3 -1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 1 2 5 30 44 46 56 60 78 82 100 104 124 127 149 150 176 175 202 201 206 205 87 0 0 0 0 0 0 0 0 0 "
    "0 0 29 46 36 37 27 28 20 20 14 14 9 8 5 5 1 2 1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -1 1 0 0 0 0 "
    "-1 0 1 -1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -20 -28 -29 -29 -28 -29 -28 -28 -28 -27 "
    "-27 -26 -25 -25 -24 -22 -21 -21 -18 -18 -16 -15 -15 -17 -17 -18 -18 -17 -17 -17 -17 -15 -15 -13 -11 -10 -8 -6 -3 -1 3 "
    "5 9 12 15 20 24 28 33 42 50 59 66 72 77 82 84 78 -6 -6 -9 -9 -14 -14 -19 -19 -24 -25 -32 -32 -39 -39 -6 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 -159 -169 -160 -162 -152 -153 -144 -145 -135 -136 -125 -126 -116 -114 -106 -104 -31 -29 -24 -23 -17 -18 "
    "-13 -12 -9 -9 -5 -6 -3 -3 -1 -1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1 0 0 0 -1 0 0 0 2 1 7 7 14 71 111 103 106 "
    "97 106 103 120 117 137 134 160 156 170 167 152 151 133 85 0 0 0 0 0 0 0 0 0 0 16 44 35 36 28 28 21 21 15 15 11 10 6 7 "
    "3 3 1 2 0 0 -27 -58 -56 -53 -51 -47 -44 -39 -34 -29 -24 -19 -16 -14 -11 -7 -6 -3 -1 0 2 4 4 6 6 6 7 8 6 7 6 5 4 3 1 0 "
    "-1 -4 -6 -6 -8 -10 -9 -11 -12 -13 -13 -14 -15 -15 -16 -16 -17 -17 -19 -17 -18 -18 -18 -19 -18 -18 -19 -17 -19 -16 -17 "
    "-14 -14 -13 -14 -11 -14 -12 -14 -13 -16 -16 -19 -19 -22 -23 -27 -27 -32 -34 -37 -38 -37 -40 -37 -40 -39 -42 -40 -44 "
    "-42 -43 -42 -44 -40 -44 -40 -41 -39 -39 -37 -37 -32 -34 -30 -29 -25 -25 -21 -19 -15 -13 -9 -6 -2 1 6 8 11 13 18 17 20 "
    "21 23 24 23 25 25 24 25 23 24 22 21 18 19 15 14 11 9 5 5 1 1 -1 -2 -3 -4 -5 -4 -5 -5 -6 -3 -5 -3 -3 -1 -1 2 3 6 5 11 "
    "10 16 16 20 20 20 16 19 18 13 13 8 8 4 4 1 2 0 1 0 2 2 3 4 8 9 12 15 19 21 27 32 38 43 49 53 58 60 63 65 67 67 69 68 "
    "68 66 65 61 60 54 51 47 42 34 29 21 16 5 -2 -12 -19 -28 -33 -41 -46 -51 -54 -60 -60 -65 -65 -67 -67 -67 -66 -64 -63 "
    "-59 -56 -53 -47 -42 -35 -30 -21 -15 -6 1 8 13 19 23 29 32 35 39 40 42 43 44 43 43 43 41 37 36 32 28 24 20 14 7 1 -2 -4 "
    "-5 -5 -7 -9 -8 -11 -13 -14 -16 -18 -20 -23 -24 -28 -30 -32 -36 -38 -42 -45 -48 -52 -55 -59 -63 -69 -79 -90 -100 -109 "
    "-115 -122 -127 -109 -20 -19 -18 -18 -16 -17 -15 -15 -13 -13 -12 -12 -11 -10 -9 -8 -8 -7 -5 -5 -4 -3 -2 -2 0 0 3 2 7 7 "
    "13 13 21 21 30 30 40 41 89 160 169 165 175 167 175 167 166 166 159 158 149 149 142 66 30 30 30 30 30 30 30 30 30 30 30 "
    "30 30 30 30 30 30 30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -17 6 3 4 2 2 1 1 0 0 0 0 0 -1 0 "
    "0 -1 -1 -2 -1 -2 -2 -2 -2 -3 -3 -4 -4 -4 -14 -77 -76 -75 -73 -71 -70 -68 -64 -63 -59 -58 -58 -58 -59 -60 -57 -59 -59 "
    "-58 -56 -56 -56 -54 -53 -53 -50 -49 -48 -46 -44 -43 -39 -39 -35 -35 -30 -28 -25 -22 -15 -12 -8 -6 -2 -2 2 1 4 2 3 0 1 "
    "-2 -4 -8 -10 -15 -18 -25 -28 -36 -40 -50 -15 0 0 0 0 0 0 0 0 -27 -41 -33 -34 -26 -26 -20 -20 -15 -14 -11 -10 -6 -6 -4 "
    "-3 -2 -1 -1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 6 22 19 16 13 9 7 4 2 0 -2 -4 -5 -7 -7 -8 -9 -9 -10 -9 -9 -8 -8 -3 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 107 114 121 125 131 133 135 136 136 134 132 129 123 118 111 104 94 83 73 60 46 32 16 -1 -17 -33 -48 -61 "
    "-74 -84 -95 -103 -111 -117 -123 -127 -129 -132 -133 -132 -131 -128 -124 -119 -113 -106 -97 -55 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1 1 4 4 11 10 19 28 58 59 73 74 88 88 106 104 125 124 144 144 172 "
    "174 196 197 181 183 161 31 30 30 30 30 30 30 30 30 30 30 30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -37 -230 "
    "-238 -259 -263 -247 -250 -229 -231 -210 -36 0 0 -51 -54 -40 -40 -27 -27 -17 -17 -10 -9 -3 -4 0 -1 0 0 0 0 0 0 0 0 1 1 "
    "1 2 2 2 4 4 6 5 8 8 10 10 12 13 15 16 19 51 125 128 136 140 147 148 154 153 158 157 160 157 158 154 145 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -108 -142 -139 -138 -134 -123 -118 -105 -98 -87 -86 -77 -76 -68 -66 -60 -58 -50 "
    "-49 -44 -42 -35 -35 -29 -28 -23 -23 -17 -17 -12 -12 -9 -8 -8 -8 -10 -9 -9 -9 -10 -9 -8 -4 14 15 14 14 14 14 5 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 31 93 89 89 88 83 81 "
    "75 69 63 54 45 35 23 12 -2 -13 -25 -35 -45 -52 -61 -67 -73 -79 -82 -86 -89 -90 -91 -91 -90 -88 -70 0 -1 0 0 0 0 0 1 0 "
    "0 0 0 0 0 -1 0 2 2 5 6 9 10 13 14 17 17 22 21 25 26 29 30 34 18 0 0 63 82 90 95 104 106 113 115 123 122 129 129 133 "
    "132 129 127 122 120 76 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 18 27 27 24 23 21 21 19 18 15 16 12 13 10 10 7 7 5 5 "
    "-19 -47 -51 -50 -55 -54 -54 -53 -51 -50 -45 -44 -40 -36 -32 -28 -22 -17 -10 -5 3 8 17 25 35 47 59 70 79 86 94 99 105 "
    "36 -3 -3 -5 -5 -8 -7 -10 -10 -14 -13 -16 -17 -21 -20 -25 -25 -29 -29 -34 -4 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -26 -158 "
    "-159 -165 -165 -171 -169 -174 -170 -153 -157 -137 -141 -125 -129 -84 -38 -24 -25 -14 -14 -6 -6 0 0 5 5 11 10 15 15 20 "
    "20 25 25 30 29 29 28 20 13 0 0 0 0 0 0 0 0 0 0 0 -6 -16 -15 -18 -17 -19 -18 -19 -18 -18 -19 -16 -17 -15 -15 22 52 58 "
    "60 64 66 71 72 77 76 87 85 98 98 115 112 132 130 153 149 176 171 187 75 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 "
    "30 30 30 0 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -123 -283 -260 -261 -223 -223 -197 -194 "
    "-183 -179 -44 0 0 0 -105 -109 -43 -43 0 0 18 17 30 29 38 38 42 43 45 0 0 0 0 0 0 0 0 100 125 124 125 121 123 117 119 "
    "113 117 112 126 122 136 133 124 122 51 9 65 65 44 45 25 26 12 11 0 0 -10 -9 -19 -18 -28 -28 -37 -37 -46 -46 -55 -64 "
    "-73 -74 -84 -84 -93 -93 -102 -102 -111 -109 -119 -117 -118 -117 -108 -107 -95 -95 -84 -82 -48 0 0 0 -31 -49 -40 -40 "
    "-30 -31 -22 -22 -13 -13 -5 -4 4 4 15 28 41 37 49 46 58 55 66 62 77 72 75 69 52 47 31 26 11 8 -5 -8 -20 -22 -32 -33 -41 "
    "-42 -49 -48 -56 -52 -58 -56 -60 -51 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -66 -54 -55 -37 -37 -21 -21 -4 -5 11 11 28 27 44 "
    "44 61 62 12 0 0 0 112 131 125 125 117 119 112 111 106 105 99 98 92 92 84 84 78 77 71 70 62 40 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 3 17 15 15 14 15 13 13 12 13 11 12 12 12 11 12 12 12 12 13 13 12 14 14 0 29 15 15 16 15 15 15 15 15 14 14 13 13 12 "
    "12 11 10 9 10 30 30 30 30 -7 -42 -45 -47 -50 -50 -53 -53 -57 -55 -60 -57 -61 -61 -62 -61 -64 -62 -64 -65 -69 -70 -76 "
    "-75 -81 -81 -86 -86 -93 -91 -97 -97 -103 -101 -109 -107 -114 -112 -76 0 0 0 0 0 0 0 0 0 0 0 0 0 -6 -47 -38 -37 -30 -29 "
    "-22 -23 -15 -16 -11 -10 -6 -5 -3 -2 0 1 3 2 6 5 8 8 10 10 12 12 15 14 16 17 25 86 88 85 83 81 78 73 70 63 57 51 43 33 "
    "27 16 6 -7 -19 -32 -42 -53 -61 -68 -76 -81 -85 -89 -92 -93 -6 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 27 75 75 78 77 79 79 82 89 97 104 111 115 121 123 127 127 130 129 129 125 125 120 68 0 0 -4 -4 -10 -9 -16 "
    "-15 -23 -23 -32 -31 -40 -41 -51 -3 0 0 0 0 0 0 0 -126 -173 -173 -191 -191 -191 -189 -170 -169 -149 -146 -129 -113 0 0 "
    "-40 -48 -36 -37 -27 -27 -19 -19 -12 -13 -7 -7 -3 -3 -1 -1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "12 77 77 72 72 68 69 62 66 61 70 69 81 79 92 91 106 104 123 121 142 138 141 140 122 120 35 0 0 0 0 0 0 0 0 0 21 45 37 "
    "36 28 28 21 21 15 15 9 10 -14 -63 -65 -64 -62 -60 -57 -52 -47 -42 -37 -29 -21 -14 -5 5 12 21 30 36 41 48 53 58 61 65 "
    "67 31 -10 -11 -11 -12 -12 -12 -12 -13 -13 -14 -14 -14 -15 -14 -5 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 -111 -115 -114 -115 -116 -114 -112 -112 -109 -107 -103 -99 -97 -92 -96 -97 -100 -103 -103 "
    "-95 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -3 -14 -14 -13 -13 -13 -13 -12 "
    "-12 -11 -12 -11 -10 -10 -10 -10 -9 -8 -9 -8 -8 -7 -7 -6 -7 -5 -6 -5 -5 -4 -4 -4 -3 -3 -3 -2 -2 -1 -2 0 -1 0 0 1 1 10 "
    "11 28 27 52 52 83 39 166 165 203 201 207 205 172 170 143 44 0 0 0 61 51 52 37 36 22 22 9 10 0 0 -8 -8 -18 -18 -31 -30 "
    "-46 -46 -62 -33 0 0 0 0 0 -54 -255 -264 -283 -290 -259 -263 -12 -69 -60 -61 -35 -35 -16 -16 -4 -4 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1 0 -1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 31 83 74 66 55 49 47 44 42 40 37 34 32 28 26 23 20 "
    "17 14 11 7 4 0 -3 -7 -10 -14 -17 -22 -26 -29 -33 -39 -49 -59 -68 -76 -83 -90 -95 -38 5 5 6 6 8 7 9 9 10 11 12 12 13 14 "
    "16 16 17 18 20 20 22 18 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 4 104 99 97 "
)
CORKSCREW_LANE_L_V= (
    "79202 -93 -121 -144 -166 -186 -202 -216 -228 -237 -244 -248 -250 -249 -247 -241 -234 -224 -211 -198 -181 -163 -142 "
    "-119 -93 -67 -36 -5 28 60 88 115 140 164 185 204 222 238 252 264 274 282 289 292 295 295 293 289 283 274 263 251 236 "
    "218 198 178 172 171 169 168 166 163 160 157 153 148 144 139 133 127 121 114 107 99 91 82 74 64 54 44 33 23 10 -12 -44 "
    "-73 -99 -121 -142 -159 -172 -184 -191 -197 -199 -198 -195 -188 -179 -167 -153 -135 -115 -336 -376 -348 -317 -285 -248 "
    "-212 -174 -144 -117 -91 -66 -44 -24 -5 13 29 43 57 67 77 85 92 97 99 102 101 100 97 93 84 78 68 56 45 49 58 66 74 79 "
    "83 87 88 89 89 88 86 81 77 71 63 56 47 39 25 17 1 -9 -29 -38 -62 -69 -96 -93 -115 -108 -136 -122 -154 -138 -170 -148 "
    "-186 -160 -201 -170 -218 -187 -237 -215 -225 -188 -162 -209 -206 -260 -225 -275 -233 -279 -215 -254 -189 -236 -171 "
    "-214 -143 -196 -125 -185 -114 -186 -110 -192 -111 -207 -124 -229 -133 -257 -145 -290 -198 163 -273 126 487 65 255 40 "
    "251 355 315 323 210 223 124 123 40 44 -26 -16 -71 -57 -95 -78 -104 -81 -93 -67 -68 -35 -25 12 9 1 -21 -27 -44 -47 -57 "
    "-59 -64 -63 -62 -60 -54 -48 -40 -30 -16 -3 12 32 51 74 97 123 152 181 214 248 287 322 357 390 422 120 -152 -128 -107 "
    "-89 -71 -54 -40 -28 -19 -11 -6 -3 -2 -4 -6 -9 -19 -26 -38 -51 -66 -56 -43 -31 -20 -8 -2 6 9 15 16 17 14 14 9 4 -4 -11 "
    "-22 -34 -46 -62 -75 -95 -113 -133 -155 -179 -197 -212 -223 -238 -250 -262 -272 -288 -304 -317 -334 -348 -362 -376 -390 "
    "-405 -418 -431 -442 -449 -459 -466 -473 -480 -486 -495 -500 -510 -531 -553 -570 -587 -601 -614 -624 -633 -639 -645 "
    "-649 -649 -652 -650 -647 -646 -639 -634 -628 -619 -611 -603 -593 -579 -570 -559 -543 -522 -499 -482 -468 -456 -448 "
    "-437 -436 -419 -431 -410 -436 -408 -451 -416 -478 -435 -518 -471 -570 -519 -521 -297 -219 532 -271 -197 -337 -257 -398 "
    "-216 -447 -305 -482 -211 -508 -273 -521 -202 -526 -236 -522 -169 -511 -170 -490 -121 -464 -120 -432 -64 -395 -61 -351 "
    "40 -335 0 -334 18 -330 11 -323 16 -311 14 -297 41 -280 39 -260 63 -237 57 -210 73 -182 52 -133 30 -62 -98 -78 -46 -13 "
    "17 858 213 309 113 -119 95 -157 -22 -106 150 162 363 639 852 152 1070 129 1031 86 1086 44 946 -57 917 -34 809 -211 756 "
    "-82 685 -304 617 -109 554 -303 498 -196 449 -259 407 -194 371 -150 344 -160 324 -46 313 -119 311 69 311 -32 263 172 "
    "214 28 177 145 142 92 115 171 96 190 80 207 64 259 56 116 62 232 515 474 617 484 625 525 637 563 650 602 664 636 676 "
    "660 685 675 686 677 679 670 668 657 652 641 632 620 607 590 575 556 534 512 487 462 444 421 408 384 374 352 347 322 "
    "324 296 305 291 293 284 253 271 235 276 227 276 241 294 277 329 320 372 374 448 471 534 553 605 622 665 677 707 713 "
    "734 732 744 735 734 715 703 299 150 107 63 10 -44 -105 -172 -242 -321 -420 -523 -611 -693 -760 -819 -865 -904 -928 "
    "-950 -954 -958 -947 -933 -907 -879 -839 -799 -747 -694 -630 -567 -493 -417 -334 -247 -150 -43 76 180 280 367 449 519 "
    "584 637 685 720 748 765 772 765 752 722 683 628 563 484 390 286 165 33 -110 -264 -427 -577 -710 -834 -939 -1032 -1112 "
    "-1176 -1227 -1267 -1293 -1310 -1309 -1307 -1291 -1270 -1238 -1205 -1159 -1112 -1057 -1002 -935 -870 -795 -721 -636 "
    "-560 -486 -440 -377 -347 -285 -269 -211 -207 -156 -162 -113 -135 -86 -123 -76 -128 -87 -155 -171 -233 -263 -274 -326 "
    "-289 -382 -339 -444 -396 -495 -442 -529 -470 -543 -478 -538 -470 -513 -443 -465 -402 -397 -390 -379 -366 -205 -172 "
    "-125 -86 -71 -35 -23 21 37 103 120 195 218 283 322 380 409 450 471 510 529 543 554 567 592 574 571 538 681 641 1124 "
    "781 1037 974 901 857 722 841 507 783 357 710 281 623 194 510 119 402 64 266 138 180 108 -36 -76 -244 -106 -228 -93 "
    "-178 -47 -98 32 12 140 124 195 167 225 204 251 239 275 269 296 293 312 314 325 327 333 335 337 337 335 333 329 325 320 "
    "314 306 298 290 289 289 291 292 294 297 299 304 306 312 316 322 328 335 342 349 357 366 375 385 395 407 418 429 443 "
    "455 472 507 547 584 617 650 678 704 728 748 764 778 787 794 795 795 788 778 764 744 514 112 74 32 -14 -65 -119 -178 "
    "-246 -319 -386 -445 -496 -542 -582 -613 -637 -657 -668 -675 -675 -669 -660 -643 -623 -597 -567 -532 -495 -452 -405 "
    "-354 -297 -239 -175 -105 -29 39 101 159 210 256 296 330 359 382 399 408 416 413 404 390 368 340 305 262 214 158 94 25 "
    "-53 -135 -222 -300 -369 -431 -488 -540 -585 -625 -661 -686 -712 -727 -745 -748 -756 -750 -752 -733 -732 -703 -696 -658 "
    "-648 -602 -587 -532 -516 -454 -447 -402 -411 -368 -382 -341 -361 -344 -360 -350 -336 -340 -302 -329 -285 -319 -271 "
    "-308 -262 -301 -258 -296 -255 -294 -257 -297 -260 -296 -254 -280 -236 -262 -222 -245 -205 -222 -184 -200 -164 -166 "
    "-137 -140 -143 -146 -150 -154 -157 -74 -155 -153 -175 -179 -137 -170 -195 -172 -190 -93 -132 -141 -140 -67 -111 -84 "
    "-138 -47 -136 -79 -191 96 38 436 416 396 398 346 518 310 573 327 594 338 574 287 512 236 446 179 338 208 306 242 170 "
    "128 -5 64 -41 52 -29 59 1 88 49 135 116 200 201 285 304 390 420 497 527 592 622 678 705 750 777 811 833 857 873 886 "
    "894 898 895 887 875 856 831 800 763 718 669 611 548 504 466 432 399 367 340 311 287 264 244 226 210 197 185 177 171 "
    "167 167 168 171 177 187 198 213 229 248 271 287 299 307 317 323 332 338 343 347 352 355 356 239 103 104 104 103 101 97 "
    "94 88 82 75 67 57 48 36 25 15 7 -2 -9 -16 -22 -28 -32 -35 -39 -41 -43 -43 -44 -44 -42 -40 -38 -34 -30 -25 -20 -13 -7 1 "
    "10 18 27 33 39 45 51 55 60 64 67 70 73 75 77 77 78 79 78 77 75 74 72 68 66 61 57 52 47 49 57 64 70 74 78 81 82 82 80 "
    "79 74 70 64 57 48 39 27 16 2 -12 -28 -45 -62 -82 -103 -124 -149 -183 -214 -242 -269 -291 -311 -329 -342 -355 -364 -369 "
    "-374 -374 -373 -369 -363 -354 -342 -330 -313 -295 -275 -253 -227 -201 -172 -141 -122 -108 -93 -79 -66 -54 -41 -30 -19 "
    "-8 2 11 20 29 37 44 51 58 63 69 74 79 82 86 89 92 93 104 123 141 156 171 184 195 205 214 220 226 230 232 233 231 230 "
    "224 219 212 201 191 179 163 148 129 110 88 66 41 20 -1 -19 -36 -50 -64 -74 -85 -91 -98 -101 -104 -104 -103 -99 -95 -88 "
    "-80 -70 -150 -357 -344 -328 -309 -289 -271 -270 -277 -279 -283 -283 -283 -281 -276 -272 -266 -258 -249 -238 -226 -214 "
    "-199 -182 -166 -147 -127 -106 -85 -59 -36 -8 19 49 109 195 273 344 406 461 508 549 580 604 618 624 622 610 589 556 516 "
    "464 403 330 248 155 52 -60 -182 -312 -450 -602 -769 -919 -1053 -1168 -1269 -1350 -1416 -1465 -1501 -1522 -1530 -1527 "
    "-1510 -1485 -1451 -1406 -1357 -1297 -1233 -1163 -1088 -1007 -923 -833 -741 -642 -542 -461 -393 -331 -275 -224 -179 "
    "-138 -103 -67 -44 -14 -2 23 21 44 26 47 14 32 -16 0 -66 -54 -133 -130 -185 -165 -173 -209 -223 -278 -251 -303 -273 "
    "-321 -290 -336 -303 -346 -311 -351 -314 -349 -316 -346 -308 -340 -302 -327 -288 -312 -275 -293 -255 -274 -241 -265 "
    "-231 -254 -223 -249 -216 -236 -207 -227 -196 -213 -183 -195 -187 -190 -191 -194 -197 -201 -202 -207 -211 -122 -23 239 "
    "282 407 230 351 285 440 276 464 245 409 244 447 253 409 128 417 307 400 98 386 302 368 154 351 282 326 248 303 212 260 "
    "224 215 196 177 162 147 136 124 117 111 106 104 103 106 108 114 142 131 189 158 242 214 300 278 365 350 458 462 560 "
    "557 659 641 731 708 792 763 833 793 859 811 862 794 840 760 791 697 712 590 592 478 436 333 272 203 62 -12 -162 -218 "
    "-337 -376 -469 -492 -554 -557 -591 -576 -583 -550 -533 -484 -444 -380 -319 -238 -157 -61 41 157 282 418 575 740 896 "
    "1047 1192 1329 1460 1586 1702 1811 1910 1999 2075 2139 2187 2219 2230 2224 2192 2137 727 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 -127 -1316 -1261 -1196 -1118 -1032 -937 -830 -716 -592 -464 -395 -347 -303 -261 -222 -185 -150 -118 "
    "-88 -61 -34 -12 10 29 46 62 74 84 94 100 104 107 107 105 101 94 87 92 115 134 153 171 186 201 213 225 235 243 250 255 "
    "258 261 262 260 258 253 247 239 230 219 206 191 174 156 141 139 137 135 132 130 125 121 117 111 105 99 92 85 76 68 58 "
    "49 39 28 16 5 -8 -21 -34 -61 -399 -415 -448 -485 -517 -545 -569 -589 -606 -619 -626 -634 -633 -634 -627 -619 -610 -594 "
    "-578 -558 -534 -510 -482 -451 -419 -386 -348 -309 -269 -228 -189 -157 -126 -97 -71 -48 -28 -7 8 21 32 41 45 50 49 47 "
    "43 37 24 13 -3 -21 -41 -64 -91 -119 -141 -137 -136 -134 -133 -135 -139 -144 -150 -157 -168 -178 -192 -204 -220 -238 "
    "-256 -274 -297 -320 -341 -367 -392 -420 -447 -478 -507 -540 -598 -660 -714 -759 -800 -833 -858 -878 -891 -899 -901 "
    "-899 -889 -878 -861 -839 -815 -786 -755 -720 -682 -641 -598 -550 -504 -451 -398 -342 -290 -243 -201 -164 -133 -105 -84 "
    "-65 -48 -39 -27 -29 -19 -35 -26 -58 -51 -99 -94 -158 -154 -238 -234 -336 -333 -450 -446 -488 -392 -257 -179 -113 318 "
    "-140 -215 -168 135 -194 194 -215 262 -234 328 -248 396 -255 467 -261 540 -261 665 -241 664 -90 665 -11 337 -247 -360 "
    "-256 681 792 1154 1514 1799 1589 1708 1339 1549 1202 1378 1105 1241 1033 1120 958 1004 877 885 786 758 659 576 477 390 "
    "301 223 149 83 25 -25 -67 -104 -130 -151 -165 -172 -172 -167 -153 -134 -109 -78 -42 3 51 107 168 238 304 370 428 486 "
    "533 584 621 664 690 724 739 374 1 9 0 -3 -26 -41 -77 -108 -151 -192 -234 -291 -343 -428 -483 -560 -585 -647 -660 -715 "
    "-716 -765 -752 -798 -768 -803 -742 -769 -692 -723 -628 -670 -559 -585 -510 -283 -164 -50 -35 53 4 120 88 160 128 186 "
    "158 203 182 218 199 227 212 235 221 237 227 238 228 235 224 227 214 215 200 196 183 176 165 154 148 143 140 137 136 "
    "134 132 131 130 130 130 129 129 130 131 132 134 136 138 139 143 146 149 153 157 160 166 155 146 134 128 121 118 113 "
    "116 114 120 121 131 -58 -55 -42 -26 -9 11 31 53 79 104 133 163 196 229 267 320 386 448 507 559 608 653 692 728 757 783 "
    "802 817 825 827 824 814 797 773 742 704 658 604 544 474 398 313 228 159 96 36 -20 -72 -119 -164 -203 -239 -271 -298 "
    "-321 -340 -356 -366 -374 -377 -376 -373 -364 -353 -339 -319 -298 -272 -244 -213 -208 -210 -212 -213 -214 -214 -214 "
    "-214 -212 -211 -209 -207 -203 -448 -518 -512 -506 -501 -494 -488 -469 -447 -426 -405 -383 -364 -339 -321 -302 -285 "
    "-266 -251 -230 -214 -194 -175 -154 -141 -125 -119 -108 -93 -103 205 144 237 178 246 219 255 239 263 254 271 264 270 "
    "262 268 262 105 -147 -150 -158 -160 -166 -168 -173 -172 -175 -174 -177 -173 -174 -172 -170 -162 -150 -136 -124 -109 "
    "-95 -79 -60 -41 -22 -5 9 25 36 48 55 63 78 99 119 135 138 137 135 131 126 119 110 102 90 78 64 48 32 21 20 16 12 10 4 "
    "-3 -6 -12 -19 -24 -29 -35 -40 -47 -52 -61 -68 -77 -82 -97 -101 -115 -121 -138 -144 -160 -161 -155 -135 -134 -121 -125 "
    "-118 -130 -126 -144 -147 -172 -178 -209 -222 -258 -276 -318 -341 -388 -417 -471 -509 -561 -611 -661 -722 -766 -839 "
    "-879 -948 -970 -1026 -1029 -1073 -1063 -1098 -1041 -1029 -967 -947 -882 -860 -793 -770 -695 -668 -576 -546 -464 94 439 "
    "322 587 647 742 836 777 830 -310 -554 -558 -539 -536 -522 -520 -507 -506 -498 -498 -493 -491 -488 -488 -489 -488 -491 "
    "-493 -496 -499 -504 -509 -513 -513 -511 -512 -513 -515 -516 -520 -524 -529 -531 -537 -531 -540 -526 -544 -521 -551 "
    "-521 -561 -510 -547 -500 -510 -418 -334 -269 -177 -250 -150 -204 -147 -191 -151 -201 -157 -220 -167 -233 -178 -265 "
    "-196 -291 -218 -297 -239 -315 -266 -355 -354 -445 -436 -494 -442 -503 -444 -488 -327 -443 -291 -359 -282 631 958 1048 "
    "2081 2349 2207 2146 -92 -656 -665 -627 -640 -624 -644 -630 -592 -592 -350 -409 -308 544 -96 536 -74 473 -27 395 63 406 "
    "130 350 134 397 205 445 201 486 303 454 438 427 418 412 509 437 665 571 845 883 1000 937 1013 994 930 921 769 808 667 "
    "784 590 747 648 770 709 789 748 790 751 773 727 747 699 720 670 692 651 697 660 710 668 721 673 727 672 730 663 728 "
    "658 729 707 752 742 707 713 646 699 622 672 592 631 550 580 501 521 448 468 18 -226 -277 -266 -310 -298 -333 -320 -353 "
    "-342 -369 -358 -379 -364 -376 -359 -363 -344 -336 -306 -289 -261 -228 -187 -161 -132 -125 -93 -136 -159 -166 -138 -147 "
    "-121 -133 -105 -119 -89 -108 -76 -97 -64 -90 -51 -83 -42 -79 -31 -75 -19 -75 0 -58 4 -65 8 -15 52 1 -48 -70 -109 -81 "
    "-124 -72 -122 -68 -142 -87 -168 -112 -198 -137 -226 -145 -234 -132 -238 -116 -267 -168 -299 -196 -247 -172 -186 -231 "
    "-232 -337 -288 -360 -297 -357 -296 -353 -289 -339 -275 -322 -262 -298 -236 -270 -209 -239 -177 -211 -164 -198 -154 "
    "-185 -147 -174 -142 -166 -138 -161 -132 -156 -134 -152 -134 -152 -141 -154 -144 -157 -151 -164 -164 -173 -173 -183 "
    "-182 -171 -165 -161 -157 -159 -164 -163 -172 -263 -190 -198 -8 813 1373 1254 1450 958 840 729 672 640 604 567 527 483 "
    "348 393 61 308 52 229 -12 159 58 95 -88 44 20 0 -21 -36 -50 -61 -70 -75 -63 -82 -32 -78 0 -66 43 -44 90 -39 95 -46 94 "
    "-38 95 -28 100 -17 104 -4 114 14 125 30 139 49 157 75 169 90 121 117 181 294 285 351 303 382 339 410 376 433 405 454 "
    "431 471 450 482 464 488 471 488 472 481 465 467 450 445 427 413 390 372 347 324 297 278 254 238 219 205 190 180 169 "
    "163 155 154 150 152 152 158 163 172 182 194 207 226 242 263 220 -282 -257 -239 -229 -216 -207 -194 -184 -171 -160 -150 "
    "-139 -127 -117 -106 -96 -84 -73 -64 -53 -42 -31 -22 -10 1 10 22 32 44 77 134 186 236 277 317 348 376 398 414 424 430 "
    "425 413 396 373 342 306 264 214 157 97 27 -46 -128 -212 -305 -403 -506 -596 -682 -755 -823 -876 -927 -964 -997 -1017 "
    "-1035 -1042 -1045 -1036 -1029 -1010 -988 -954 -925 -882 -844 -789 -749 -682 -637 -561 -514 -449 -426 -370 -359 -307 "
    "-304 -255 -262 -215 -232 -189 -213 -175 -211 -207 -234 -242 -237 -257 -225 -279 -237 -299 -260 -323 -287 -355 -309 "
    "-354 -298 -340 -285 -324 -272 -308 -256 -285 -234 -256 -202 -209 -182 -189 -196 -205 -213 -145 -159 -170 -206 -163 "
    "-186 -175 -164 -108 -137 -110 -124 -162 -128 -132 -161 -179 -152 -177 -167 -166 -189 -199 -171 68 70 305 300 297 297 "
    "298 435 314 542 397 623 463 668 502 702 540 730 572 753 598 757 617 742 694 744 728 654 653 534 634 535 638 557 647 "
    "581 661 608 679 659 758 765 849 855 926 932 983 989 1025 1026 1044 1038 1042 1025 1011 982 951 908 859 800 733 658 574 "
    "485 385 277 157 12 -122 -247 -357 -458 -543 -619 -680 -731 -769 -797 -812 -818 -812 -797 -774 -740 -698 -649 -590 -524 "
    "-451 -369 -280 -182 -77 35 129 212 289 361 430 494 554 609 661 707 509 247 272 293 307 316 318 314 304 290 267 239 204 "
    "163 114 61 1 -44 -65 -86 -104 -122 -137 -151 -166 -177 -187 -196 -205 -209 -215 -218 -221 -221 -222 -219 -216 -213 "
    "-206 -200 -193 -185 -175 -164 -151 -133 -117 -105 -92 -84 -78 -72 -68 -67 -70 -71 -77 -86 -94 -106 -121 -135 -153 -174 "
    "-196 -218 -245 -273 -301 -332 -364 -400 -433 -466 -494 -523 -546 -568 -587 -606 -619 -632 -643 -651 -656 -662 -664 "
    "-663 -663 -659 -655 -650 -641 -633 -622 -611 -599 -586 -570 -560 -553 -549 -545 -541 -540 -537 -536 -537 -536 -539 "
    "-540 -542 -547 -550 -554 -561 -565 -573 -580 -587 -595 -604 -614 -622 -634 -644 -655 -666 -676 -687 -696 -708 -716 "
    "-728 -733 -741 -736 -743 -723 -740 -705 -738 -693 -746 -701 -768 -721 -700 -517 -288 -288 -272 -383 -268 -347 -278 "
    "-292 -284 -225 -288 -291 -292 -259 -289 -139 -288 -41 -282 184 -194 382 -156 459 -212 541 -223 566 -202 600 -179 703 "
    "-146 760 -95 797 -52 960 1170 1841 1990 2220 1897 2095 1717 2050 1812 2086 1965 2127 2077 2109 2005 1907 1788 1665 "
    "1538 1404 1263 1114 962 815 677 546 427 315 215 124 45 -25 -84 -132 -172 -198 -219 -227 -226 -217 -198 -172 -135 -91 "
    "-39 23 92 171 259 336 404 471 532 587 640 687 730 768 801 828 850 866 875 878 874 864 843 818 782 740 688 626 557 478 "
    "391 294 200 117 41 -29 -96 -155 -206 -254 -293 -327 -355 -376 -392 -402 -405 -403 -396 -382 -364 -339 -312 -277 -238 "
    "-193 -144 -90 -31 -114 -161 -120 -84 -49 -17 13 39 63 85 104 120 135 147 155 162 166 168 166 163 156 146 135 121 103 "
    "83 60 36 20 10 1 -9 -16 -23 -29 -34 -38 -40 -43 -43 -43 -42 -39 -37 -33 -27 -22 -15 -6 2 12 23 35 48 62 81 103 123 141 "
    "158 173 185 196 204 212 216 219 219 219 215 210 202 192 181 166 151 132 111 89 64 37 8 -26 -66 -104 -139 -169 -197 "
    "-220 -240 -258 -270 -280 -287 -290 -289 -286 -280 -270 -256 -241 -222 -199 -175 -146 -115 -82 -44 -3 38 69 93 117 140 "
    "163 183 204 223 242 259 276 292 307 321 334 346 358 367 377 386 393 398 405 408 412 413 414 446 505 559 609 652 691 "
    "725 752 774 791 800 804 801 791 775 327 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -408 -965 -1002 -1027 -1043 -1050 -1047 "
    "-1036 -1017 -989 -955 -913 -865 -809 -748 -680 -607 -526 -441 -351 -284 -229 -179 -132 -89 -50 -15 18 46 70 92 110 124 "
    "134 142 145 145 141 134 123 107 90 67 41 11 -22 "
)
CORKSCREW_LANE_R_E= (
    "-2327 73 73 65 65 55 57 47 47 39 39 29 30 21 22 13 13 4 4 -4 -6 -13 -15 -24 -25 -33 -36 -45 -46 -55 -55 -65 -66 -70 "
    "-70 -67 -68 -65 -65 -61 -63 -61 -61 -57 -59 -57 -58 -54 -57 -54 -55 -53 -54 -53 -53 -52 -55 -55 -58 -57 -58 -59 -60 "
    "-22 0 0 0 0 0 0 0 0 0 0 -15 -19 -19 -17 -17 -16 -15 -14 -14 -12 -13 -11 -11 -9 -10 -9 -8 -8 -7 -6 -7 -5 -5 -5 -4 -4 -3 "
    "-3 -3 -2 -2 -2 -2 -1 -1 -1 0 -1 0 -1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1 0 1 1 3 2 4 4 7 6 8 9 12 11 "
    "15 15 18 18 23 22 27 27 32 31 5 0 0 0 0 0 0 0 33 95 103 105 113 114 123 122 131 130 137 136 143 141 135 132 116 101 0 "
    "0 0 33 47 48 36 36 26 26 16 16 8 8 0 0 -8 -7 -16 -17 -25 -26 -36 -36 -47 -48 -34 -45 -87 -86 -98 -101 -113 -116 -117 "
    "-116 -109 -110 -101 -102 -95 -95 -87 -87 -80 -81 -73 -72 -65 -65 -9 0 0 0 0 0 -9 -32 -28 -27 -23 -24 -19 -20 -16 -16 "
    "-13 -13 -10 -10 -8 -8 -5 -6 -3 -4 -2 -3 -1 -1 0 -1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 12 15 14 14 13 12 11 10 8 7 5 3 1 -2 -4 "
    "-6 -9 -14 -17 -22 -25 -26 0 0 0 0 0 0 0 1 0 0 0 -1 0 1 0 0 0 -1 0 0 0 1 -1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1 1 4 5 10 10 17 18 27 28 39 39 53 50 30 151 170 169 187 186 "
    "203 201 219 216 233 145 0 0 0 0 0 28 62 61 39 40 22 22 10 11 2 3 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -1 -1 "
    "-3 -33 -85 -84 -85 -84 -86 -82 -83 -79 -79 -72 -73 -66 -65 -56 -55 -46 -43 -36 -31 -25 18 25 75 81 129 134 182 183 181 "
    "136 60 61 31 31 12 11 1 2 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -1 -1 -1 -2 -4 -3 -6 -6 -9 -9 -13 -13 -17 -17 -23 -23 "
    "-28 -29 -37 -36 -36 -119 -131 -132 -144 -144 -156 -154 -168 -165 -176 -175 -186 -182 -64 0 0 0 0 0 0 0 0 0 -19 -53 -42 "
    "-41 -31 -31 -22 -21 -14 -13 -7 -6 -1 -1 3 4 33 62 56 48 41 31 20 10 -5 -15 -29 -38 -51 -46 1 1 -4 -4 -9 -10 -18 -17 "
    "-18 -19 -10 -10 -3 -4 2 2 7 7 11 11 15 15 18 18 21 21 23 23 26 25 27 28 2 0 0 0 0 0 0 0 17 97 90 82 71 62 49 38 23 8 "
    "-6 -19 -30 -41 -51 -59 -66 -72 -78 -81 -34 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 13 111 112 115 114 114 "
    "113 112 109 106 101 97 91 84 78 69 63 60 59 58 56 54 53 52 50 49 47 46 43 38 36 31 16 12 12 9 8 6 6 3 3 0 1 -2 -2 -23 "
    "-34 -45 -50 -62 -66 -81 -83 -98 -101 -117 -117 -135 -134 -154 -151 -171 -169 -189 -185 -191 -110 -30 -30 -30 -30 -30 "
    "-30 -30 -30 -30 -30 -30 -74 -71 -71 -62 -62 -55 -54 -47 -47 -41 -40 -34 -34 -29 -28 -23 -23 -18 -17 -12 -12 -6 -6 0 0 "
    "6 5 12 11 18 17 23 24 29 29 35 35 41 42 48 48 56 56 63 64 71 72 31 31 122 125 138 140 154 154 168 167 181 182 193 192 "
    "188 186 161 48 0 0 0 0 0 36 48 49 35 35 23 24 14 15 8 7 3 3 0 0 0 0 0 -35 -76 -74 -74 -73 -70 -67 -64 -60 -55 -51 -44 "
    "-38 -31 -24 -20 -17 -13 -10 -7 -4 -1 1 4 5 8 10 12 13 14 16 16 18 18 19 19 19 20 19 18 19 18 22 26 32 35 39 41 43 46 "
    "46 47 48 46 46 45 42 18 0 0 0 0 0 0 0 0 0 0 0 0 0 -10 -71 -81 -90 -97 -104 -109 -113 -117 -118 -120 -119 -118 -116 "
    "-112 -108 -102 -95 -88 -78 -69 -57 -45 -32 -17 -2 9 21 31 41 49 59 65 73 79 84 90 93 97 99 101 103 103 103 102 101 98 "
    "96 92 87 82 77 70 72 11 0 0 0 0 0 -1 -1 -2 -3 -6 -5 -10 -10 -15 -15 -21 -21 -29 -28 -37 -36 -46 -14 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 -183 -184 -185 -178 -179 -172 -171 -163 -160 -153 -149 -138 -135 -123 -119 -106 -102 -93 -92 -85 -84 -56 -46 "
    "-40 -40 -34 -35 -29 -28 -24 -23 -19 -18 -13 -14 -8 -8 -4 -3 1 2 5 6 11 10 15 14 19 19 24 23 28 27 31 32 35 35 40 40 45 "
    "46 51 51 59 58 66 66 67 30 30 30 30 47 126 129 144 145 162 163 173 173 158 158 139 140 124 123 107 106 33 0 1 53 40 41 "
    "31 31 22 22 15 14 9 9 5 4 1 2 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -27 -42 -44 -47 -47 -48 -50 -48 -50 -49 "
    "-49 -47 -48 -45 -44 -42 -40 -37 -35 -31 -28 -24 -21 -17 -15 -10 -11 -7 -6 -3 -3 -2 -2 -1 -1 0 -2 -2 -4 -5 -7 -8 -12 "
    "-13 -17 -19 -23 -26 -31 -35 -40 -44 -50 -52 -57 -58 -64 -65 -68 -69 -73 -72 -74 -75 -77 -74 -76 -74 -23 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -20 -26 -26 -23 -23 -13 37 36 34 33 28 27 21 20 18 18 16 16 14 14 13 14 12 12 12 12 11 "
    "13 11 12 12 13 14 14 15 16 17 19 19 22 21 24 25 27 27 28 30 31 30 33 32 35 34 34 35 36 34 37 35 37 35 36 34 37 34 35 "
    "33 34 30 30 24 26 22 17 15 9 8 2 1 -4 -4 -7 -8 -11 -8 -12 -10 -10 -9 -9 -6 -7 -2 -1 3 6 9 9 14 13 17 18 18 18 21 19 20 "
    "18 19 17 17 13 14 9 10 4 4 -1 -4 -9 -12 -17 -21 -28 -31 -36 -40 -44 -46 -51 -51 -56 -56 -57 -58 -59 -58 -59 -57 -58 "
    "-54 -54 -50 -49 -45 -42 -38 -34 -28 -25 -19 -17 -11 -9 -6 -2 0 3 4 8 8 10 11 12 14 14 14 14 14 14 13 13 11 10 9 6 6 5 "
    "9 12 14 18 18 20 22 22 22 23 22 21 21 18 17 15 11 10 5 2 -2 -7 -13 -16 -24 -27 -37 -41 -50 -55 -60 -65 -70 -74 -78 -79 "
    "-84 -83 -87 -87 -87 -37 -11 -9 -8 -7 -7 -4 -4 -3 -2 0 0 3 2 6 5 10 10 16 15 21 22 29 28 37 37 45 16 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 205 231 230 240 238 244 241 244 236 1 33 38 30 31 24 25 19 19 15 14 11 11 7 7 5 4 2 3 1 1 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 -1 0 -1 -1 -1 -1 -2 -1 -2 -2 -1 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -2 -3 -2 -2 -3 "
    "-3 -3 -3 -3 -4 -4 -4 -5 -4 -6 -6 -6 -7 -8 -8 -64 -77 -75 -70 -67 -62 -57 -50 -45 -37 -32 -24 -22 -16 -14 -9 -9 -7 -6 "
    "-6 -7 -7 -12 -10 -18 -19 -26 -29 -38 -41 -53 -57 -71 -76 -90 -98 -107 -116 -114 -120 -118 -123 -119 -63 0 0 0 0 0 -26 "
    "-34 -34 -28 -28 -22 -22 -18 -18 -13 -13 -10 -10 -6 -6 -4 -4 -2 -2 -1 -1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 1 0 -1 0 1 -1 0 1 0 0 10 55 53 50 47 44 39 36 30 25 19 14 7 -1 -9 -17 -25 -33 -38 -43 -49 -54 -59 -60 -42 0 0 0 1 "
    "-1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 21 45 45 45 46 45 44 43 "
    "42 39 38 35 33 29 26 22 18 13 9 3 -2 -10 -18 -26 -32 -39 -43 -49 -52 -55 -58 -60 -60 -61 -61 -15 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 4 77 80 82 83 85 85 85 83 82 79 77 72 67 63 56 50 42 34 27 24 22 18 17 13 11 8 6 3 0 -2 -5 -7 -11 "
    "-13 -15 -18 -22 -23 -27 -29 -32 -35 -37 -40 -43 -46 -55 -64 -73 -80 -88 -93 -98 -103 -106 -109 -110 -51 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 3 3 8 8 16 16 27 26 39 40 53 54 42 146 161 155 172 166 182 178 203 205 225 225 59 0 0 "
    "0 0 41 59 60 38 39 22 23 9 9 0 0 -9 -8 -22 -21 -38 -38 -59 -59 -46 0 0 0 0 -197 -308 -314 -299 -303 -282 -283 -124 0 0 "
    "0 0 0 -45 -55 -40 -41 -28 -29 -18 -18 -10 -10 -4 -4 0 0 3 3 6 6 10 9 13 13 16 16 20 20 24 24 27 43 126 119 112 104 96 "
    "86 84 81 81 76 79 74 76 73 75 72 74 73 75 74 76 76 80 79 83 55 0 0 0 0 0 0 0 41 53 53 39 39 26 25 12 12 -1 -1 -14 -14 "
    "-28 -28 -41 -42 -56 -56 -19 0 -14 -90 -81 -78 -70 -67 -58 -55 -48 -45 -38 -35 -29 -27 -20 -18 -12 -12 -4 -5 2 1 8 7 12 "
    "13 17 15 20 18 17 16 14 14 12 12 11 12 11 11 10 10 8 9 8 7 7 6 4 5 4 3 2 1 1 0 -2 -2 -3 -5 -5 -7 -10 -10 -14 -13 -17 "
    "-17 -19 -20 -21 -23 -23 -23 -26 -24 -26 -26 -27 -26 -26 -27 -26 -26 -26 -25 -25 -24 -23 -23 -23 -22 -23 -22 -23 -21 "
    "-25 -23 -25 -25 -27 -27 -28 -28 -26 -26 -24 -25 -22 -24 -21 -23 -21 -23 -22 -22 -22 -21 -20 -21 -19 -19 -18 -19 -17 "
    "-18 -16 -16 -15 -15 -15 -14 -14 -14 -13 -13 -12 -12 -11 -11 -12 -10 -10 -9 -9 -9 -6 -8 -6 -7 -3 -4 1 1 4 5 8 9 12 11 "
    "15 15 19 17 20 21 23 23 25 25 26 22 22 18 21 18 21 18 21 21 26 25 30 31 29 32 31 33 32 36 38 41 43 48 51 58 61 67 75 "
    "83 88 95 99 105 107 110 112 114 80 28 25 25 23 22 19 20 16 16 14 14 10 11 8 8 5 6 2 3 0 0 -3 -2 -5 -5 -6 -5 -3 -4 -3 "
    "-2 -2 -2 -1 0 0 0 0 1 1 2 2 1 3 2 2 2 3 3 2 3 2 2 2 3 1 2 1 2 0 1 0 0 -1 -2 -3 -4 -6 -7 -10 -10 -15 -14 -20 -20 -25 "
    "-26 -32 -32 -39 -34 0 0 0 -103 -113 -113 -122 -120 -130 -127 -135 -132 -141 -137 -143 -139 -127 -123 -103 -101 -85 -83 "
    "-68 -35 -30 -30 -30 -30 -30 -30 30 30 30 30 30 30 30 17 5 6 12 12 18 18 19 19 13 13 7 8 2 3 -1 -2 -5 -4 -8 -8 -11 -10 "
    "-12 -12 -13 -12 -14 -13 -13 -13 -12 -12 -11 -11 -8 -9 -7 -6 -3 53 74 77 84 88 99 100 113 115 131 131 150 149 171 167 "
    "191 188 215 112 0 0 0 0 0 0 0 0 0 0 0 0 0 11 30 29 22 22 16 16 11 12 8 7 7 7 13 12 17 18 15 16 5 6 -9 -9 -89 -89 -104 "
    "0 0 0 0 -58 -187 -188 -178 -175 -184 -179 -201 -195 -202 -195 -150 -138 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 "
    "-30 45 50 63 64 78 77 89 88 97 96 106 102 111 108 114 110 118 114 125 122 130 130 119 119 90 88 37 61 55 54 30 23 8 7 "
    "-4 -4 -13 -12 -21 -19 -28 -26 -34 -34 -42 -41 -49 -50 -57 -58 -66 -67 -74 -74 -82 -82 -90 -89 -99 -97 -98 -99 -90 -89 "
    "-80 -80 -71 -70 -60 -59 -51 -49 -37 -34 -22 -22 -9 -6 4 5 16 18 29 28 41 39 51 51 61 61 71 70 81 79 91 88 99 96 100 93 "
    "80 74 59 56 40 37 26 23 10 9 -1 -3 -12 -13 -21 -20 -29 -27 -34 -32 -38 -37 -42 -40 -47 -44 -59 -61 -83 -85 -109 -111 "
    "-138 -139 -152 -152 -136 -31 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 172 213 222 227 235 230 235 228 231 117 0 3 42 34 "
    "34 28 27 22 22 16 16 12 12 8 8 4 5 3 2 1 1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -1 -1 -2 -2 -5 -6 -8 -9 -13 -13 -19 -19 -25 -25 -32 -33 "
    "-41 -41 -5 -18 -104 -104 -114 -114 -124 -122 -133 -131 -141 -138 -132 -127 -113 -107 -94 -89 -78 -73 -54 0 0 0 0 0 0 "
    "-41 -36 -37 -29 -30 -23 -24 -17 -18 6 16 20 20 24 21 25 24 30 32 39 40 45 47 50 51 54 54 57 55 57 56 56 55 54 52 50 47 "
    "46 41 38 34 31 25 20 14 8 1 -3 -9 -12 -17 -20 -23 -25 -27 -28 -29 -29 -30 -28 -27 -26 -24 -21 -17 -14 -10 -5 0 6 11 17 "
    "20 21 25 27 28 30 34 33 36 38 38 39 41 41 43 42 44 42 44 43 44 42 43 42 41 40 41 42 46 46 50 49 52 50 53 51 52 50 49 "
    "44 8 5 5 3 3 0 0 -3 -4 -8 -8 -14 -15 -23 -22 -32 -32 -43 -43 -53 0 0 -12 -113 -117 -133 -135 -153 -154 -172 -173 -176 "
    "-177 -163 -164 -152 -152 -139 -65 -30 -30 -30 -30 -30 -57 -70 -71 -63 -63 -55 -56 -48 -49 -43 -42 -37 -36 -31 -31 -26 "
    "-26 -20 -21 -16 -15 -11 -10 -5 -5 0 1 5 5 11 11 15 15 21 20 26 25 30 30 35 35 40 40 46 46 52 53 59 60 97 112 116 118 "
    "129 129 141 141 152 153 163 163 175 174 186 184 180 179 34 0 0 0 0 0 0 0 0 34 44 44 34 33 24 23 16 16 10 9 5 5 1 2 0 0 "
    "-1 -1 -1 -2 -3 -2 -4 -3 -6 -50 -47 -44 -39 -35 -35 -33 -32 -31 -30 -28 -29 -26 -27 -26 -25 -25 -24 -23 -25 -22 -23 -24 "
    "-22 -23 -23 -22 -24 -23 -24 -24 -24 -24 -21 -21 -19 -19 -17 -17 -17 -16 -17 -16 -16 -16 -18 -18 -19 -19 -21 -22 -24 "
    "-25 -28 -29 -32 -34 -36 -39 -43 -48 -52 -56 -60 -62 -66 -67 -69 -70 -72 -72 -71 -67 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 15 22 21 23 21 22 22 19 20 17 17 15 13 12 10 7 4 2 0 -4 -7 "
    "-10 -15 -21 -26 -32 -36 -40 -43 -47 -48 -51 -51 -53 -36 -7 -6 -7 -5 -6 -5 -4 -4 -4 -3 -4 -2 -2 -2 -1 -1 -1 0 0 2 1 10 "
    "9 23 24 43 43 102 121 149 150 183 182 218 217 255 252 247 181 0 0 0 52 66 66 37 36 16 17 5 5 0 0 0 0 0 0 0 0 0 0 0 0 "
    "-3 -3 -17 -17 -44 -43 -81 -81 -11 -63 -234 -236 -269 -270 -233 -233 -194 -194 -157 -27 0 -80 -55 -56 -33 -34 -16 -17 "
    "-5 -6 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 32 34 33 31 28 24 22 17 16 14 13 12 11 10 8 8 6 6 5 5 3 3 3 1 2 1 "
    "1 0 1 0 0 0 0 2 0 0 0 -2 -2 -2 -4 -3 -4 -5 -5 -5 -6 -6 -5 -5 -6 -5 -6 -5 -5 -5 -4 -4 -4 -3 -2 -2 -1 0 1 2 3 3 5 4 5 5 "
    "6 5 4 5 5 4 4 3 2 1 0 -1 -2 -3 -6 -6 -9 -10 -11 -10 -12 -12 -13 -13 -15 -15 -15 -17 -18 -19 -20 -21 -22 -23 -20 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1 0 0 1 1 1 1 1 2 2 2 2 3 3 3 4 4 5 4 6 5 7 6 7 8 8 38 45 38 34 "
    "26 22 17 14 8 7 2 2 -3 -3 -5 -7 -7 -7 -6 0 0 0 0 0 0 0 0 0 8 18 21 28 28 33 35 37 38 43 42 46 47 51 51 54 55 57 59 62 "
    "62 64 66 68 68 71 71 74 74 76 "
)
CORKSCREW_LANE_R_V= (
    "82899 307 325 340 353 363 373 379 384 387 387 385 381 374 365 355 340 324 305 285 260 234 206 174 140 104 65 24 -21 "
    "-74 -124 -169 -210 -249 -282 -313 -340 -362 -382 -397 -408 -417 -421 -422 -420 -415 -406 -394 -379 -360 -340 -315 -288 "
    "-258 -224 -192 -188 -192 -196 -197 -196 -195 -190 -185 -177 -169 -158 -146 -132 -117 -99 -81 -60 -39 -15 11 38 66 97 "
    "129 163 200 237 298 373 445 511 572 627 677 722 760 793 820 841 856 862 863 856 842 819 789 750 479 0 0 0 0 0 0 0 0 0 "
    "0 0 0 -595 -830 -875 -912 -937 -956 -965 -968 -962 -949 -929 -903 -869 -830 -784 -734 -678 -616 -549 -477 -398 -317 "
    "-257 -206 -158 -114 -74 -37 -2 28 57 80 106 121 139 149 163 165 173 167 171 159 156 134 129 99 86 49 32 7 26 16 34 21 "
    "38 22 37 18 33 8 24 -5 8 -24 -15 -53 -68 -95 -112 -116 -146 -133 -186 -166 -219 -192 -247 -196 -243 -185 -236 -166 "
    "-208 -123 -170 -67 -127 -9 -106 -30 -122 -52 -158 -79 -197 -106 -232 -140 -272 -174 213 579 155 634 381 600 508 558 "
    "514 443 414 334 346 272 270 206 206 148 150 99 105 62 69 33 42 14 25 5 16 2 18 -17 -52 -103 -131 -171 -191 -220 -233 "
    "-254 -257 -267 -265 -264 -254 -245 -229 -210 -187 -159 -129 -93 -55 -13 35 86 141 200 265 336 403 467 526 583 634 229 "
    "81 112 139 164 184 198 208 212 212 204 194 177 157 129 98 61 18 -29 -83 -139 -169 -194 -216 -235 -253 -272 -287 -303 "
    "-315 -328 -339 -349 -355 -363 -370 -373 -377 -378 -381 -379 -379 -375 -375 -367 -363 -356 -349 -335 -317 -298 -287 "
    "-277 -268 -262 -263 -268 -273 -283 -296 -310 -326 -345 -368 -391 -420 -442 -470 -498 -527 -558 -590 -626 -661 -698 "
    "-745 -814 -878 -933 -979 -1015 -1044 -1064 -1078 -1085 -1082 -1076 -1064 -1046 -1023 -996 -967 -931 -893 -853 -808 "
    "-764 -714 -663 -610 -554 -495 -435 -367 -313 -253 -213 -158 -133 -82 -74 -24 -31 15 -8 35 -5 36 -22 18 -58 -27 -118 "
    "-165 -247 -302 -330 -402 -346 -480 -398 -508 -410 -510 -411 -497 -395 -463 -362 -393 -342 -351 -360 -245 -278 -74 -100 "
    "-86 -102 -91 -97 -99 -87 -69 -76 -73 -87 -25 -83 -70 -76 -80 -93 -49 -32 110 -17 198 -98 290 -192 349 -253 427 -316 "
    "417 -295 441 -269 465 -241 486 -208 184 -169 -150 -128 -108 -205 -71 -230 -43 -218 -27 754 327 -272 -264 -250 -287 "
    "-196 -296 -140 -236 -82 -122 -110 -7 -144 305 258 317 315 289 281 308 304 244 194 254 258 207 196 275 242 324 180 397 "
    "161 472 116 483 89 462 199 441 178 425 368 406 376 365 346 328 379 294 429 263 479 244 511 298 538 341 559 382 590 437 "
    "570 545 600 602 496 512 366 511 401 526 433 543 468 560 501 573 529 587 551 595 570 600 581 599 585 594 580 581 567 "
    "560 545 534 516 501 480 459 442 428 413 401 384 374 355 348 324 322 291 297 270 260 214 157 170 124 174 109 160 111 "
    "157 123 165 137 173 149 176 151 173 152 170 156 172 159 173 162 -126 -233 -225 -232 -225 -230 -225 -225 -221 -222 -216 "
    "-215 -210 -207 -203 -199 -197 -199 -206 -211 -214 -218 -220 -221 -222 -219 -219 -215 -211 -206 -202 -192 -188 -177 "
    "-169 -158 -148 -135 -124 -107 -95 -79 -63 -45 -14 30 69 106 135 164 184 205 218 229 234 236 232 226 211 197 174 147 "
    "116 81 40 -4 -56 -109 -167 -231 -297 -365 -431 -491 -545 -595 -638 -678 -711 -739 -765 -784 -799 -812 -821 -820 -822 "
    "-816 -810 -798 -786 -769 -751 -730 -708 -682 -656 -625 -597 -569 -554 -528 -520 -491 -490 -456 -467 -429 -448 -407 "
    "-437 -390 -431 -380 -435 -382 -448 -399 -397 -241 -175 470 -136 -284 -216 -300 -251 -329 -293 -357 -323 -373 -345 -379 "
    "-356 -353 -358 -368 -352 -334 -339 -261 -318 -292 -291 -97 -257 142 -217 161 -171 217 -117 272 -60 304 -8 364 39 420 "
    "78 463 110 501 137 510 156 706 171 850 179 871 194 876 209 869 205 851 223 821 174 805 224 825 237 840 323 850 350 627 "
    "97 90 77 858 876 1582 1549 1798 1457 1651 1332 1503 1236 1373 1151 1245 1063 1112 961 971 851 836 738 703 625 575 509 "
    "453 393 336 283 235 190 149 113 79 50 24 3 -16 -29 -43 -48 -55 -54 -66 -113 -160 -204 -240 -275 -303 -327 -348 -364 "
    "-376 -383 -387 -386 -384 -374 -365 -349 -330 -310 -285 -256 -226 -190 -153 -112 -67 -21 15 44 73 100 127 152 177 199 "
    "222 244 264 283 300 318 334 347 363 374 386 397 405 -103 -106 -102 -99 -98 -99 -86 -62 -38 -17 2 20 37 50 64 75 87 94 "
    "101 106 109 111 111 108 105 98 90 79 68 54 39 20 1 -14 -9 -3 -1 2 2 1 -1 -6 -11 -18 -27 -37 -47 -61 -76 -91 -109 -128 "
    "-148 -167 -192 -216 -240 -266 -294 -322 -353 -389 -427 -461 -491 -519 -543 -564 -582 -596 -608 -615 -623 -621 -626 "
    "-616 -620 -602 -604 -578 -579 -546 -548 -506 -508 -460 -462 -408 -418 -372 -396 -346 -377 -324 -359 -313 -312 -229 "
    "-178 -202 -191 -240 -187 -229 -176 -220 -168 -210 -160 -207 -152 -201 -149 -198 -145 -196 -150 -200 -148 -201 -149 "
    "-201 -143 -193 -134 -186 -127 -171 -105 -155 -90 -141 -68 -117 -54 -94 -37 -64 -15 -30 9 0 37 64 110 142 175 203 225 "
    "245 262 564 285 952 352 902 294 644 268 774 225 517 158 742 75 374 -31 619 -114 215 -302 267 -446 -635 -560 -690 -651 "
    "16 19 319 453 621 432 497 268 373 191 295 156 256 159 252 193 280 253 339 340 419 411 452 449 479 483 501 507 519 524 "
    "529 531 533 532 532 528 524 517 511 500 489 476 461 443 423 401 377 353 336 327 316 307 298 291 282 276 269 263 260 "
    "254 250 248 245 243 242 241 242 242 243 246 247 252 256 259 265 272 278 285 292 295 303 305 309 313 315 316 319 319 "
    "319 317 317 313 313 306 304 297 189 31 26 19 12 5 -2 -1 0 0 0 0 0 -2 -3 -4 -7 -9 -12 -15 -18 -23 -26 -32 -36 -41 -47 "
    "-53 -60 -66 -73 -80 -88 -98 -120 -144 -167 -186 -202 -217 -228 -237 -243 -247 -248 -247 -243 -237 -228 -218 -204 -188 "
    "-171 -150 -128 -103 -76 -47 -14 19 57 103 156 204 250 290 326 360 388 412 433 449 461 468 471 468 463 451 434 413 387 "
    "355 318 276 228 176 119 55 -11 -72 -129 -181 -229 -272 -311 -344 -374 -399 -419 -435 -446 -454 -456 -456 -450 -442 "
    "-428 -412 -392 -368 -340 -309 -275 -236 -195 -152 -125 -105 -87 -70 -53 -37 -23 -8 4 16 28 37 47 55 63 69 76 80 84 87 "
    "89 90 91 90 88 86 83 80 78 78 78 79 80 82 84 88 92 97 102 109 115 123 131 140 149 160 171 184 195 210 223 238 255 271 "
    "292 328 360 390 419 444 468 488 506 521 534 544 551 554 556 553 549 539 528 513 495 472 447 312 0 0 0 0 0 0 0 0 0 0 "
    "-226 -414 -435 -450 -461 -470 -474 -473 -470 -461 -451 -437 -417 -396 -370 -342 -311 -274 -237 -195 -149 -80 4 80 149 "
    "206 258 301 335 362 380 388 389 379 363 335 300 252 199 133 60 -24 -115 -217 -326 -443 -567 -699 -842 -1006 -1153 "
    "-1283 -1393 -1485 -1560 -1619 -1658 -1687 -1698 -1698 -1684 -1662 -1627 -1584 -1533 -1476 -1409 -1339 -1263 -1181 "
    "-1096 -1007 -911 -817 -712 -611 -527 -460 -394 -339 -282 -241 -189 -160 -115 -97 -57 -51 -17 -20 8 -7 17 -10 10 -30 "
    "-15 -67 -58 -123 -149 -209 -248 -261 -274 -244 -283 -244 -282 -242 -281 -241 -279 -240 -277 -239 -275 -237 -272 -237 "
    "-269 -233 -266 -233 -261 -229 -256 -229 -250 -223 -241 -217 -230 -205 -209 -190 -197 -203 -207 -212 -217 -222 -226 "
    "-229 -233 -237 -240 -243 -146 -248 -251 -253 -183 -105 4 84 233 191 301 69 196 179 292 195 291 190 221 214 231 241 190 "
    "138 261 253 201 121 303 209 209 161 285 228 275 212 253 213 259 254 249 244 240 234 229 225 219 214 208 203 196 191 "
    "185 188 170 205 177 218 179 227 184 233 187 232 182 218 164 198 147 190 134 179 126 173 126 170 126 177 136 186 144 "
    "200 164 221 185 244 209 269 250 301 314 354 382 385 414 402 449 442 482 472 503 494 518 507 527 513 528 511 521 500 "
    "503 481 477 451 439 411 392 361 333 297 265 232 203 176 152 129 111 95 79 69 62 56 54 55 59 65 75 87 104 121 144 168 "
    "196 226 262 299 340 384 423 461 496 529 560 587 612 634 654 505 449 459 464 466 466 461 453 440 425 405 381 353 322 "
    "286 246 204 183 170 157 143 130 115 103 89 75 61 48 34 21 7 -6 -20 -33 -46 -60 -73 -86 -100 -112 -125 -138 -151 -163 "
    "-196 -245 -289 -329 -363 -392 -418 -437 -452 -463 -469 -470 -468 -461 -450 -434 -416 -393 -366 -335 -302 -264 -222 "
    "-177 -129 -75 -19 40 97 150 199 245 288 328 364 397 426 453 476 495 511 524 531 536 537 533 526 513 497 476 451 421 "
    "385 347 304 287 276 261 -54 -65 -76 -88 -99 -107 -119 -129 -140 -149 -158 -169 -178 -187 -196 -205 -214 -222 -231 -240 "
    "-250 -260 -269 -279 -302 -336 -368 -396 -422 -441 -460 -475 -484 -493 -497 -500 -498 -495 -488 -479 -468 -453 -436 "
    "-418 -397 -373 -346 -319 -288 -257 -222 -179 -128 -79 -35 4 37 68 92 112 128 137 143 145 141 132 119 99 75 47 14 -26 "
    "-68 -116 -170 -227 -289 -354 -425 -502 -574 -640 -698 -749 -792 -828 -857 -880 -896 -906 -911 -910 -903 -893 -876 -858 "
    "-834 -806 -775 -740 -703 -662 -618 -573 -523 -472 -426 -388 -355 -325 -298 -275 -255 -236 -222 -204 -196 -178 -182 "
    "-161 -176 -152 -180 -151 -196 -160 -220 -180 -256 -211 -303 -251 -359 -325 -410 -413 -437 -453 -359 -405 -280 -391 "
    "-231 -359 -201 -332 -165 -295 -163 -247 -200 -220 -240 791 105 729 812 645 958 549 1044 525 1060 557 1032 510 878 624 "
    "826 674 447 335 -192 123 -320 92 -241 104 -120 124 -21 159 65 204 155 266 252 342 345 396 399 430 436 453 458 468 470 "
    "477 478 484 480 485 478 480 470 468 456 448 433 421 401 385 360 341 309 285 245 219 187 167 139 127 106 100 86 87 79 "
    "86 86 79 -196 -175 -152 -125 -96 -62 -27 11 54 99 148 200 258 389 724 828 926 981 1073 1107 1194 1206 1286 1272 1350 "
    "1302 1377 1279 1362 1179 1297 1056 1151 938 1011 911 765 655 427 381 167 82 -100 -181 -334 -405 -525 -579 -673 -707 "
    "-772 -789 -828 -826 -841 -821 -813 -776 -750 -699 -653 -663 -736 -654 -563 -466 -360 -260 -196 -139 -86 -37 9 52 90 "
    "126 159 187 214 235 255 270 282 292 296 298 296 291 281 269 251 231 206 178 148 155 172 187 200 209 218 223 226 228 "
    "226 222 216 208 196 182 167 148 127 103 77 48 17 -16 -52 -91 -131 -175 -241 -325 -401 -468 -526 -577 -617 -651 -676 "
    "-694 -702 -705 -700 -688 -670 -645 -613 -576 -534 -484 -430 -371 -304 -234 -156 -73 16 115 226 331 429 519 602 678 748 "
    "810 865 911 950 981 1003 1014 1017 1009 990 961 918 865 798 720 628 523 406 275 135 6 -112 -219 -319 -407 -488 -557 "
    "-617 -669 -709 -741 -764 -779 -1061 -1105 -1091 -1067 -1037 -1000 -958 -896 -829 -755 -677 -595 -508 -413 -336 -279 "
    "-227 -174 -129 -82 -40 1 39 77 106 130 143 157 171 174 527 478 536 485 527 493 508 477 477 444 433 401 398 380 377 364 "
    "351 -87 -99 -114 -125 -136 -146 -156 -163 -170 -175 -181 -183 -188 -188 -191 -185 -174 -163 -150 -138 -124 -107 -95 "
    "-81 -70 -58 -50 -39 -33 -25 -18 -12 1 21 40 53 58 56 53 50 46 40 33 28 20 9 0 -10 -22 -27 -23 -20 -22 -19 -22 -24 -28 "
    "-31 -37 -43 -48 -54 -62 -70 -80 -89 -102 -114 -126 -142 -154 -172 -185 -206 -220 -244 -253 -264 -262 -276 -273 -288 "
    "-287 -307 -305 -327 -325 -351 -348 -378 -375 -409 -403 -441 -437 -477 -478 -524 -530 -564 -567 -575 -575 -564 -630 "
    "-643 -700 -697 -738 -728 -771 -753 -793 -744 -746 -692 -692 -637 -633 -572 -568 -501 -493 -411 -408 -323 179 657 357 "
    "684 643 799 854 808 803 -388 -699 -712 -707 -710 -704 -702 -694 -692 -681 -675 -665 -654 -644 -633 -621 -607 -595 -581 "
    "-568 -552 -539 -523 -506 -484 -463 -447 -431 -423 -411 -407 -397 -397 -381 -390 -365 -386 -353 -389 -346 -400 -345 "
    "-416 -327 -402 -343 -449 -455 -497 -510 -438 -485 -376 -482 -338 -483 -371 -479 -400 -473 -418 -461 -426 -466 -424 "
    "-471 -434 -458 -435 -450 -429 -414 -404 -375 -365 -314 -274 -251 -208 -177 -151 762 216 1252 1400 1278 2168 1587 -63 "
    "-60 -170 -230 -334 -406 -461 -491 -580 -659 -690 -613 -196 -137 -145 1051 -236 989 483 809 107 658 -32 531 -165 405 8 "
    "301 -208 220 12 152 -52 113 9 88 133 86 149 105 214 150 330 218 517 546 690 585 590 606 711 956 917 1016 878 968 785 "
    "919 815 932 862 946 905 959 924 947 902 916 867 879 824 837 799 863 845 910 884 952 916 983 935 1006 940 1017 940 1015 "
    "951 959 866 786 862 810 889 785 832 721 744 628 630 506 492 375 361 257 245 156 148 73 69 8 -525 -760 -752 -771 -754 "
    "-759 -736 -730 -699 -683 -645 -614 -557 -517 -450 -403 -354 -320 -279 -250 -210 -239 -255 -249 -213 -213 -177 -181 "
    "-145 -152 -115 -128 -90 -106 -68 -88 -45 -73 -28 -73 -35 -103 -71 -147 -104 -174 -140 -202 -164 -204 -188 -217 -214 "
    "-201 -202 -175 -198 -155 -183 -129 -178 -113 -173 -96 -168 -73 -162 -43 -142 12 -114 43 -92 54 -101 -56 -121 -103 -85 "
    "-118 -88 -163 -114 -174 -115 -171 -118 -173 -123 -178 -130 -186 -144 -195 -153 -206 -168 -217 -183 -227 -194 -228 -211 "
    "-222 -236 -247 -258 -265 -275 -110 -209 -110 -83 -179 -171 -138 -84 -177 -157 -126 -157 -115 -89 -157 -153 -51 -129 "
    "-95 -136 -66 -212 -83 -97 -231 -234 -220 -249 -249 -200 -233 -235 -144 -221 -173 -79 27 53 42 23 55 94 58 18 84 75 134 "
    "99 89 143 165 182 100 146 189 175 140 127 140 159 187 152 310 317 296 273 249 224 195 269 200 269 170 224 116 172 68 "
    "129 27 91 -3 65 -23 47 -30 43 -25 50 -10 70 23 95 71 137 149 182 215 221 271 279 353 358 425 427 488 489 541 539 585 "
    "578 616 606 634 621 639 620 629 604 602 571 558 518 495 449 412 358 309 249 200 149 107 66 34 -1 -21 -45 -58 -71 -74 "
    "-77 -72 -65 -50 -34 -10 17 49 -388 -403 -356 -302 -247 -186 -123 -63 -8 42 90 133 173 210 242 273 299 322 341 356 367 "
    "377 380 381 376 370 356 342 320 296 268 233 196 152 133 139 146 152 154 156 156 152 147 142 132 120 105 86 64 41 15 "
    "-12 -40 -72 -105 -139 -176 -214 -254 -294 -338 -385 -442 -492 -540 -581 -622 -654 -684 -709 -730 -747 -760 -769 -776 "
    "-778 -777 -771 -767 -754 -744 -724 -708 -680 -662 -624 -605 -560 -540 -501 -503 -464 -472 -433 -449 -404 -429 -382 "
    "-414 -365 -405 -354 -397 -343 -336 -237 -177 -222 -213 -283 -219 -283 -219 -284 -222 -289 -222 -284 -214 -276 -205 "
    "-269 -193 -258 -180 -244 -167 -230 -168 -212 -170 -188 -172 -172 -173 -66 -174 -116 -173 -50 -172 -28 -171 67 -169 114 "
    "-168 133 -169 210 -168 168 -169 166 -167 223 -169 476 -165 472 155 463 178 454 216 444 274 431 261 413 405 407 460 416 "
    "549 417 568 415 196 -198 -108 -119 -118 418 467 855 835 969 761 879 673 785 609 691 538 592 457 485 352 334 211 185 88 "
    "59 -14 -46 -98 -127 -161 -184 -205 -219 -228 -232 -228 -220 -206 -185 -159 -127 -91 -48 0 54 112 175 228 277 324 368 "
    "408 447 482 514 544 569 592 612 626 640 647 651 651 647 638 624 604 582 551 519 478 433 384 353 327 306 282 264 245 "
    "228 214 199 187 179 169 163 158 155 153 85 -387 -379 -370 -359 -347 -334 -318 -302 -284 -264 -256 -258 -259 -260 -259 "
    "-258 -254 -252 -248 -241 -237 -229 -221 -212 -203 -193 -181 -170 -156 -143 -129 -114 -97 -81 -64 -45 -28 -2 41 80 116 "
    "148 177 201 223 243 254 267 273 275 273 269 258 245 228 204 178 147 111 73 29 -20 -71 -128 -186 -235 -275 -315 -352 "
    "-385 -417 -446 -472 -496 -517 -537 -553 -567 -579 -589 -596 -602 -606 -606 -607 -605 -601 -595 -589 -581 -569 -560 "
    "-557 -560 -567 -570 -576 -579 -583 -587 -591 -593 -597 -599 -602 -604 -607 -609 -612 -612 -616 -616 -619 -621 -622 "
    "-625 -626 -629 -630 -634 -636 -640 -644 -647 -650 -643 -644 -619 -627 -582 -607 -539 -585 -490 -565 -441 -550 -411 "
    "-566 -575 -682 -713 -705 -729 -594 -682 -528 -633 -470 -566 -409 -484 -348 -361 -354 -358 -361 -196 -166 -56 -55 -52 "
    "-49 -46 -45 24 36 339 242 858 220 824 491 792 955 772 1382 761 1461 1250 1666 173 -218 -28 705 786 699 1289 719 1351 "
    "1008 1397 1193 1423 1274 1354 1252 1250 1171 1108 1020 926 820 721 627 543 462 391 326 268 218 173 138 109 86 71 61 61 "
    "65 76 93 118 150 186 229 281 338 403 476 555 632 705 774 841 903 961 1015 1065 1108 1149 1181 1210 1230 1243 1250 1247 "
    "1237 1216 1187 1146 1097 1033 961 876 780 671 583 524 466 411 357 305 256 209 164 122 82 46 11 -18 -49 -74 -97 -116 "
    "-134 -148 -159 -170 -174 -177 -179 -176 -172 -182 -408 -578 -629 -674 -709 -738 -760 -773 -782 -781 -777 -765 -747 "
    "-724 -696 -662 -623 -579 -531 -477 -419 -357 -288 -217 -139 -56 32 136 239 333 421 504 579 648 711 767 816 858 894 921 "
    "940 952 953 946 930 902 866 817 758 689 606 514 409 293 195 123 54 -9 -70 -124 -176 -222 -265 -301 -335 -364 -387 -407 "
    "-423 -433 -441 -443 -442 -436 -427 -415 -397 -378 -353 -326 -295 -269 -275 -281 -285 -290 -293 -295 -296 -296 -296 "
    "-294 -292 -289 -284 -279 -274 -267 -259 -251 -242 -232 -221 -210 -198 -184 -171 -156 -142 -132 -124 -115 -108 -100 -93 "
    "-84 -77 -69 -61 -53 -46 -38 -31 -23 -15 -8 0 7 15 23 30 38 45 53 61 68 87 112 137 160 179 197 213 226 237 246 252 257 "
    "258 258 255 249 241 231 218 202 184 164 140 114 85 55 21 -18 -62 -103 -141 -175 -205 -231 -253 -272 -287 -298 -305 "
    "-308 -309 -306 -298 -289 -275 -258 -237 -215 -188 -158 -124 -89 -49 -6 40 78 111 144 174 203 228 253 276 296 315 332 "
    "346 360 370 379 386 391 392 393 391 386 380 370 359 345 328 "
)


def corkscrew_lanes():
    return dict((side, {'length': CORKSCREW_LENGTH, 'step': CORKSCREW_STEP, 'width': CORKSCREW_WIDTH,
                        'e': _unpack(e, 0.001), 'v': _unpack(v, 0.001)})
                for side, e, v in ((1, CORKSCREW_LANE_L_E, CORKSCREW_LANE_L_V),
                                   (-1, CORKSCREW_LANE_R_E, CORKSCREW_LANE_R_V)))


# --- traffic parameters (C22 search): tactics / map parameters used once an opponent is seen
TAC_TUNED= {
    'a_o': 20.323083,
    'a_tr': 3.217866,
    'a_us': 22.572074,
    'acc_sd': 13.097955,
    'd0': 3.667556,
    'dv_pass': 0.390721,
    'dv_sq': 3.49023,
    'engage_d': 23.750013,
    'k_commit': 0.023271,
    'k_gap': 1.571285,
    'k_vsd': 1.401837,
    'lane_k': 0.925867,
    'lat_keep': 2.5,
    'lat_m': 0.257854,
    'lat_v': 0.578863,
    'len_side': 5.631663,
    'lp_x': 0.436218,
    'ret_gap': 3.37063,
    'rho': 0.0,
    'sep_min': 2.304588,
    'sim_acc': 6.350889,
    'sim_brk': 9.110458,
    'sim_hyp': 0.690493,
    'sim_t': 4.404192,
    't_abort': 0.875541,
    't_c_max': 1.445867,
    't_commit': 8.862415,
    't_inf': 2.909325,
    't_now': 1.265182,
    't_tr': 2.8,
    'tran_k': 0.994821,
    'v_pass_min': 29.383143,
    'x_pass0': 7.303917,}
MAP_TRAFFIC= {
    'abs_slip_m': 0.183818,
    'brake_dead_m': 0.477869,
    'dev_max': 23.478727,
    'fb_m': 25.166918,
    'k_acc_m': 3.496519,
    'k_ang': -0.144316,
    'k_brk_m': 0.464678,
    'k_e': 0.014304,
    'look_min': 8.437144,
    'look_t': 0.173275,
    'off_d': 1.894649,
    'off_k': 0.059881,
    't_lead': 0.005472,
    'tc_ki': 1.725791,
    'tc_slip': 0.401131,
    'tc_slip_run': 0.169724,
    'tc_steer': 0.541027,
    'up_rpm_m': 18633.925653,
    'v_scale': 1.048104,}
# <<< C17 tactics <<<


# ---------------------------------------------------------------- track table (packed constants)
def _unpack(text, scale):
    '''"first d1 d2 ..." (integers: first value, then differences) -> list of floats * scale.'''
    out, acc= [], 0
    for tok in text.split():
        acc+= int(tok)
        out.append(acc * scale)
    return out


def corkscrew_table():
    '''Corkscrew racing-line table from the CORKSCREW_* constants; centre line rebuilt from the heading
    (closure error spread over the lap so the loop closes exactly).'''
    e= _unpack(CORKSCREW_E, 0.001)
    v= _unpack(CORKSCREW_V, 0.001)
    hd= _unpack(CORKSCREW_HD, 0.00001)
    n, h= len(hd), CORKSCREW_STEP
    xs, ys= [0.0], [0.0]
    for i in range(n):
        if i < n - 1:
            a= 0.5 * (hd[i] + hd[i + 1])
        else:   # closing segment back to s = 0: heading difference wrapped
            a= hd[i] + 0.5 * ((hd[0] - hd[i] + math.pi) % (2 * math.pi) - math.pi)
        xs.append(xs[-1] + h * math.cos(a))
        ys.append(ys[-1] + h * math.sin(a))
    ex, ey= xs[n], ys[n]   # should be (0, 0)
    cx= [xs[i] - ex * i / n for i in range(n)]
    cy= [ys[i] - ey * i / n for i in range(n)]
    lx= [cx[i] - math.sin(hd[i]) * e[i] for i in range(n)]
    ly= [cy[i] + math.cos(hd[i]) * e[i] for i in range(n)]
    k= []
    for i in range(n):   # line curvature (C17 tactics): heading change over +-3 samples
        a, b= (i - 3) % n, (i + 3) % n
        h1= math.atan2(ly[i] - ly[a], lx[i] - lx[a])
        h2= math.atan2(ly[b] - ly[i], lx[b] - lx[i])
        ds= 0.5 * (math.hypot(lx[i] - lx[a], ly[i] - ly[a]) + math.hypot(lx[b] - lx[i], ly[b] - ly[i]))
        k.append(((h2 - h1 + math.pi) % (2 * math.pi) - math.pi) / max(ds, 1e-6))
    return {'length': CORKSCREW_LENGTH, 'step': h, 'width': CORKSCREW_WIDTH,
            'e': e, 'v': v, 'hd': hd, 'cx': cx, 'cy': cy, 'k': k}


def make_params():
    return Params(**EXPERT_TUNED)


def make_map_params():
    return MapParams(**CORKSCREW_MAP)


class Pilot(object):
    '''Chooses the driver at the first sensor packet and supervises the racing line.'''
    # a line that does not fit the track: during the first lap the pilot cannot get back on it (GIVE_UP_M in one
    # go) or keeps falling off (GIVE_UP_FB times). One late reply / one slide must not cost us the line.
    MAP_GIVE_UP_FB= 6
    MAP_GIVE_UP_M= 800.0

    def __init__(self, trackname='unknown', verbose=True):
        self.force= (trackname or 'unknown').strip().lower()
        self.verbose= verbose
        self.drv= None
        self.mode= None
        self.tactics= True   # C17 opponent logic (False: no opponent handling)
        self.traffic= False  # an opponent was seen (the first-lap line give-up is off then)
        self.fb_from= None   # distance at which the running fallback began

    @staticmethod
    def looks_like_corkscrew(s):
        '''Standing start on Corkscrew: grid just behind the start line (distFromStart in the last 250 m of
        a 3608 m lap, or the first metres) and a 12 m wide track from the +-45 deg range finders.'''
        L= CORKSCREW_LENGTH
        dfs= s.get('distFromStart', -1.0)
        if not (L - 250.0 <= dfs <= L + 1.0 or 0.0 <= dfs <= 30.0):
            return False
        track= s.get('track')
        if type(track) is not list or len(track) != 19 or abs(s.get('angle', 0.0)) > 0.2:
            return False
        if min(track[0], track[-1]) <= 0 or max(track[0], track[-1]) >= 190:
            return False
        w= track[0] * math.sin(math.radians(45) + s['angle']) + track[-1] * math.sin(math.radians(45) - s['angle'])
        return abs(w - CORKSCREW_WIDTH) < 1.5

    def _start(self, s):
        if self.force == 'corkscrew':
            use_map, why= True, 'forced by -t corkscrew'
        elif self.force not in ('unknown', '', 'auto'):
            use_map, why= False, 'forced by -t %s' % self.force
        else:
            use_map= self.looks_like_corkscrew(s)
            why= 'auto-detected' if use_map else 'track not recognised'
        self.drv= MapDriver(make_params(), make_map_params(), corkscrew_table() if use_map else None,
                            tac=Tactics(TacParams(**TAC_TUNED), log_max=0, lanes=corkscrew_lanes()) if self.tactics else None)
        self.mode= 'corkscrew racing line' if use_map else 'sensor pilot'
        if self.verbose:
            print('WeShowSpeed pilot: %s (%s)' % (self.mode, why))

    def __call__(self, s):
        if self.drv is None:
            self._start(s)
        d= self.drv
        if not self.traffic and min(s.get('opponents') or [200.0]) < 199.0:
            self.traffic= True
            d.mp.__dict__.update(MAP_TRAFFIC)   # in traffic we leave the line on purpose
        if d.tab is None or d.fb_until is None:
            self.fb_from= None
        elif self.fb_from is None:
            self.fb_from= d.travel
        stuck= self.fb_from is not None and d.travel - self.fb_from > self.MAP_GIVE_UP_M
        if d.tab is not None and self.force != 'corkscrew' and not self.traffic and d.travel < d.L \
                and (stuck or d.n_fb >= self.MAP_GIVE_UP_FB):
            d.tab= None   # wrong track or a line that does not fit: sensor pilot from here on
            self.mode= 'sensor pilot'
            if self.verbose:
                print('WeShowSpeed pilot: racing line dropped after %d fallbacks' % d.n_fb)
        return d(s)


PILOT= None


def drive(c):
    '''WeShowSpeed driving function (replaces drive_example): sensors c.S.d -> actions c.R.d.'''
    global PILOT
    if PILOT is None:
        PILOT= Pilot(c.trackname)
    S, R= c.S.d, c.R.d
    a= PILOT(S)
    R['steer']= a['steer']
    R['accel']= a['accel']
    R['brake']= a['brake']
    R['gear']= a['gear']
    R['clutch']= a['clutch']
    R['meta']= 0
    return


# ---- BEGIN GENERATED DATA (ws_pilot/submit/build_single.py) ----
# Corkscrew racing line: per-track ES vector + line_opt corrections, built offline; regenerate with
# py -3.14 -m ws_pilot.submit.build_single. Do not edit by hand.
CORKSCREW_LENGTH= 3608.450045078824
CORKSCREW_STEP= 1.0001247353322684
CORKSCREW_WIDTH= 12.0

EXPERT_TUNED= {
    'a_brake': 21.137873596183105,
    'abs_slip': 0.11940656273624135,
    'comb_min': 0.2993319360589235,
    'd_margin': 7.24596204607522,
    'df': 0.0016491200052656083,
    'df_brake': 0.001254337792778097,
    'down_rpm': 16698.465555983053,
    'edge_pos': 0.8374850391677817,
    'edge_rmin': 19.13575645957122,
    'edge_v': 0.6780304490991771,
    'geom_a': 0.7461081193730763,
    'geom_c': 4.235289544477891,
    'geom_e': 1.3267620262570414,
    'grip_margin': 0.0,
    'group_frac': 0.8816912901377284,
    'k_acc': 0.10245665260487294,
    'k_ang': 1.2779494720376419,
    'k_brk': 0.2859407236962701,
    'k_comb': 0.019794065917237574,
    'k_edge': 2.209428552666701,
    'k_fc': 0.09513598526328308,
    'k_lat': 0.21065608724825519,
    'k_pos': 0.5153030444042216,
    'look_max': 79.32951616360637,
    'look_min': 14.1617817072257,
    'look_t': 0.8064362735324584,
    'mu': 2.029213711923265,
    'shift_hold': 13.0,
    'steer_rate': 0.07824825766961419,
    'tcs_slip': 0.13537761666330167,
    'v_corner_min': 10.029145580868258,
    'wheelbase': 3.7601427750450163,
}
CORKSCREW_MAP= {
    'v_scale': 1.05151879493225,
    't_lead': 0.008319302222866549,
    'look_t': 0.16694822626549935,
    'look_min': 10.79988094915224,
    'look_max': 45.0,
    'k_e': 0.025334541173016548,
    'k_ang': -0.13338992260355476,
    'k_acc_m': 3.8360435896303153,
    'k_brk_m': 0.32994042290375625,
    'brake_dead_m': 0.5870182143563494,
    'dev_max': 3.9914688053042067,
    'dev_back': 2.0,
    'v_check': 10.0,
    'ang_max': 0.9,
    'dmg_jump': 30.0,
    'fb_m': 144.0811542707967,
    'tc_slip': 0.4548955775098659,
    'tc_slip_run': 0.17752298436536207,
    'tc_steer': 0.48399565275273576,
    'tc_ki': 1.659925162711232,
    'tc_v0': 2.0,
    'launch_d': 165.06473682511887,
    'launch_blend': 1.0,
    'up_rpm_m': 18639.999211393933,
    'abs_slip_m': 0.18372300564888783,
    'launch_slip': 20.42516024746735,
    'launch_nodown': 155.8420882463813,
    'launch_clutch': 0.5912790057580889,
    'launch_clutch_t': 0.32579948793166535,
    'launch_look_min': 5.0287824319603285,
    'brk_full': 7.52844997985811,
}
# line offset, mm (first value, then per-metre differences)
CORKSCREW_E= (
    "715 55 55 45 45 34 35 24 23 14 14 5 4 -7 -5 -16 -16 -26 -24 -36 -35 -44 -44 -54 -54 -63 -63 -73 -72 -81 -80 -90 -88 "
    "-93 -92 -89 -88 -85 -85 -83 -82 -80 -80 -77 -77 -77 -76 -74 -75 -74 -75 -72 -75 -73 -74 -73 -75 -74 -75 -73 -74 -72 "
    "-74 -72 -72 -71 -70 -69 -68 -66 -67 -64 -63 -62 -60 -59 -57 -55 -54 -49 -50 -46 -45 -42 -39 -37 -34 -32 -30 -28 -26 "
    "-23 -25 -19 -21 -19 -18 -16 -17 -14 -14 -15 -14 -13 -15 -13 -14 -14 -15 -15 -17 -17 -22 -21 -23 -22 -26 -7 4 7 7 10 9 "
    "13 13 15 16 19 19 22 22 25 26 18 0 0 0 0 0 0 0 0 0 53 79 85 87 93 94 100 101 105 105 109 108 111 111 112 110 112 108 "
    "111 106 107 103 102 97 99 94 98 93 96 93 98 96 100 100 104 105 111 111 119 120 128 130 128 130 117 121 109 114 102 108 "
    "98 104 93 98 87 91 78 81 67 69 55 54 40 39 22 22 3 0 -18 -22 -42 -47 -67 -74 -95 -104 -125 -134 -159 -163 -173 -179 "
    "-178 -181 -181 -183 -181 -184 -179 -181 -176 -176 -171 -170 -163 -161 -153 -151 -141 -138 -128 -123 -112 -106 -96 -92 "
    "-85 -82 -75 -72 -65 -63 -56 -55 -48 -47 -42 -40 -36 -35 -32 -30 -26 -27 -23 -24 -20 -22 -20 -20 -18 -20 -15 -15 -10 "
    "-10 -7 -6 -2 -2 0 1 3 3 5 5 7 6 8 7 9 8 8 7 9 6 8 5 6 5 7 8 9 11 10 10 10 10 11 9 10 9 7 7 5 4 3 0 -2 -4 -6 -8 -11 -14 "
    "-17 -20 -25 -31 -37 -42 -47 -51 -54 -58 -60 -62 -36 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1 0 3 3 7 6 12 "
    "13 19 19 28 27 38 37 39 0 0 102 121 127 146 149 171 172 194 195 216 216 238 238 257 256 276 277 293 293 311 308 326 "
    "322 340 334 325 320 278 272 235 228 196 190 161 137 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 "
    "-30 -30 -30 -30 -30 -30 -30 -30 -53 -58 -65 -64 -70 -68 -74 -72 -77 -75 -79 -79 -80 -78 -80 -80 -80 -80 -79 -76 -73 "
    "-69 -63 -59 -15 -14 41 41 95 95 147 146 153 151 131 128 92 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 30 -21 -55 -57 "
    "-68 -68 -79 -79 -88 -88 -97 -96 -104 -103 -108 -108 -115 -111 -118 -115 -121 -118 -127 -127 -136 -136 -147 -145 -157 "
    "-155 -168 -167 -178 -178 -190 -191 -203 -202 -217 -215 -230 -229 -231 -230 -213 -210 -193 -191 -174 -172 -154 -152 "
    "-135 -133 -119 -117 -104 -102 -90 -89 -77 -76 -67 -67 -57 -12 0 0 0 0 0 0 0 0 0 0 0 0 -5 -20 -18 -18 -17 -17 -17 -17 "
    "-19 -18 -21 -21 -18 -17 -4 -5 7 7 18 17 28 27 37 37 45 29 0 0 0 0 0 0 0 0 0 0 0 104 124 124 128 127 130 127 129 127 "
    "127 123 122 118 116 110 108 101 95 90 86 82 77 75 73 70 69 67 68 67 68 68 70 71 73 76 78 83 85 91 95 101 106 114 117 "
    "123 124 129 129 135 134 137 137 140 138 141 138 139 137 138 134 134 129 130 124 124 117 116 108 107 99 99 99 105 103 "
    "69 23 24 16 16 8 9 0 0 -12 -12 -25 -25 -38 -38 -52 -50 0 0 0 0 0 0 0 0 0 0 -17 -241 -268 -277 -303 -311 -332 -338 -359 "
    "-361 -380 -380 -397 -393 -410 -403 -417 -409 -402 -393 -358 -347 -311 -293 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 "
    "-30 -30 -30 -30 -30 -74 -80 -68 -67 -56 -55 -44 -43 -33 -32 -21 -22 -10 -11 0 0 11 11 21 21 32 31 43 42 54 53 65 65 77 "
    "60 30 30 30 30 30 57 202 201 216 221 240 244 267 268 290 292 313 314 336 335 357 355 358 355 335 332 311 307 285 281 "
    "257 250 230 220 198 189 44 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 2 38 31 31 24 24 19 18 14 13 9 9 6 5 3 3 1 2 0 0 0 0 "
    "0 0 0 0 0 -9 -38 -39 -37 -37 -37 -35 -35 -34 -35 -33 -34 -34 -32 -33 -31 -31 -33 -31 -30 -30 -30 -29 -29 -29 -28 -28 "
    "-27 -27 -26 -26 -26 -25 -24 -25 -25 -30 -32 -34 -37 -37 -40 -39 -39 -39 -39 -37 -36 -33 -30 -28 -23 -20 -15 -10 -5 2 7 "
    "15 22 30 37 48 58 70 79 89 96 103 109 115 117 122 122 124 123 111 -17 -17 -21 -21 -26 -25 -29 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 -51 -153 -158 -173 -177 -194 -197 -216 -229 -249 -261 -279 -288 -307 -312 -330 -333 -339 "
    "-343 -331 -331 -320 -318 -303 -301 -285 -280 -263 -256 -238 -229 -210 -146 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 "
    "-30 -30 -30 -49 -54 -45 -45 -35 -36 -27 -26 -18 -17 -9 -8 1 0 10 10 19 20 28 29 38 38 48 48 58 58 68 68 68 30 30 30 30 "
    "30 30 30 30 30 30 30 30 30 44 197 222 227 253 257 284 287 307 308 298 300 287 287 275 273 259 259 243 241 225 223 207 "
    "202 186 182 163 159 144 142 129 126 113 112 99 97 86 85 73 73 62 61 52 51 30 0 0 9 34 35 27 28 22 21 17 16 12 11 7 -5 "
    "-14 -15 -19 -20 -23 -25 -28 -29 -32 -32 -36 -36 -38 -38 -40 -41 -43 -42 -45 -42 -46 -44 -46 -44 -47 -46 -47 -47 -50 "
    "-49 -52 -52 -54 -55 -59 -58 -62 -63 -66 -67 -71 -73 -76 -78 -83 -84 -89 -92 -95 -98 -105 -105 -113 -113 -118 -120 -125 "
    "-126 -131 -131 -136 -135 -140 -138 -143 -141 -145 -145 -146 -146 -146 -145 -139 -137 -131 -129 -123 -120 -116 -114 "
    "-109 -108 -103 -101 -97 -96 -90 -90 -86 -84 -80 -79 -74 -74 -70 -69 -64 -64 -60 -59 -55 -9 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 -25 -28 -27 -24 -23 -20 -20 -16 -16 -12 -13 -8 -9 -4 -5 -1 -1 3 3 7 6 11 11 14 14 19 18 22 22 26 27 30 19 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 22 60 58 58 55 54 51 49 46 44 40 37 33 30 25 23 15 11 5 0 -3 -8 -11 -15 -17 -18 -21 -21 "
    "-22 -23 -23 -22 -21 -18 -18 -14 -13 -8 -5 -1 4 10 15 21 28 35 41 47 50 56 59 62 65 67 69 70 70 71 69 68 66 65 60 58 54 "
    "50 44 39 31 25 19 15 14 11 9 6 5 2 1 -3 -5 -6 -10 -11 -15 -16 -19 -22 -24 -26 -29 -31 -35 -37 -39 -43 -44 -48 -52 -58 "
    "-64 -68 -74 -78 -79 -85 -86 -90 -91 -92 -93 -94 -92 -92 -92 -90 -88 -86 -29 -11 -9 -10 -8 -9 -6 -7 -5 -5 -4 -3 -2 -2 0 "
    "0 2 2 5 5 8 9 12 13 17 18 23 23 29 30 36 20 0 0 0 0 0 0 0 0 0 0 0 0 0 110 139 142 155 157 171 174 188 188 204 206 222 "
    "222 239 240 255 257 262 266 260 266 258 262 255 257 249 250 242 243 232 233 221 222 209 207 195 192 179 174 161 76 30 "
    "30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 16 17 11 11 7 6 2 2 -1 -1 -4 -4 -7 "
    "-8 -9 -10 -13 -13 -16 -16 -18 -19 -21 -22 -24 -25 -21 -102 -126 -124 -125 -121 -121 -115 -114 -109 -109 -107 -109 -107 "
    "-110 -108 -110 -108 -109 -109 -110 -108 -110 -109 -109 -109 -110 -108 -110 -109 -110 -109 -110 -108 -110 -109 -110 "
    "-108 -111 -109 -114 -110 -115 -111 -116 -113 -117 -116 -118 -118 -120 -119 -122 -121 -124 -123 -127 -125 -129 -127 "
    "-132 -130 -134 -133 -131 -128 -111 -107 -92 -89 -19 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -2 -29 -29 -24 -24 "
    "-20 -19 -16 -16 -12 -12 -9 -10 -6 -7 -4 -4 -3 -3 -1 -1 0 -1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1 0 0 0 0 0 -1 1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 19 33 34 "
    "35 38 38 39 40 41 41 42 41 41 41 39 40 39 37 35 34 32 29 28 25 22 20 15 13 11 10 8 7 5 2 2 0 -2 -3 -3 -6 -8 -10 -12 "
    "-12 -14 -15 -18 -19 -21 -23 -24 -26 -28 -29 -31 -34 -39 -43 -46 -51 -53 -56 -58 -61 -62 -64 -64 -41 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1 1 2 2 6 5 9 9 13 14 19 19 26 25 "
    "33 69 104 105 117 121 137 140 155 158 172 174 188 189 202 203 215 215 227 226 238 235 247 243 254 251 260 255 265 259 "
    "268 262 272 270 273 270 235 231 189 187 87 30 30 30 30 30 30 30 30 30 30 -30 -30 -30 -30 -30 -30 -45 -151 -154 -191 "
    "-195 -231 -235 -275 -277 -306 -307 -297 -298 -281 -283 -267 -268 -251 -251 -234 -234 -219 -216 -199 -199 -181 -180 "
    "-162 -160 -145 -144 -129 -128 -115 -114 -101 -100 -87 -87 -74 -75 -61 -62 -50 -49 -38 -38 -27 -28 -17 -16 -6 -7 4 4 14 "
    "14 24 24 32 33 42 43 51 51 60 61 69 68 77 79 85 86 94 94 102 102 110 110 113 113 101 102 87 89 75 76 63 65 50 52 36 38 "
    "23 24 8 9 -6 -7 -23 -22 -40 -38 -56 -58 -62 -64 -60 -62 -58 -60 -56 -60 -56 -59 -54 -57 -53 -53 -50 -51 -44 -46 -40 "
    "-40 -34 -33 -28 -26 -19 -18 -10 -9 -1 0 4 6 11 14 18 22 26 28 32 34 35 38 39 42 41 42 42 42 41 41 40 37 36 35 31 29 25 "
    "22 17 14 9 6 -1 -3 -7 -10 -14 -16 -19 -20 -23 -25 -26 -26 -28 -27 -29 -27 -27 -27 -26 -24 -22 -20 -19 -16 -13 -9 -8 -6 "
    "-4 -4 -2 -1 -1 1 0 1 2 2 2 1 3 4 7 7 11 12 14 15 18 17 20 19 23 23 27 30 36 37 41 43 47 46 51 50 53 53 55 54 54 54 54 "
    "53 52 50 49 46 46 41 40 35 33 27 24 19 16 12 11 7 8 7 10 8 12 11 18 17 23 23 30 32 41 41 51 53 63 66 76 81 91 96 103 "
    "107 116 118 126 128 133 137 142 143 147 148 146 145 141 140 135 134 128 127 119 117 110 106 99 95 90 88 81 80 74 73 66 "
    "66 59 59 0 0 0 0 0 0 0 0 0 0 22 35 29 29 23 24 17 17 12 11 6 5 0 -1 -7 -17 -50 -48 -51 -51 -52 -51 -53 -50 -52 -50 -49 "
    "-47 -46 -43 -42 -38 -37 -31 -29 -23 -21 -15 -15 -10 -10 -7 -8 -7 -8 -7 -11 -12 -16 -16 -23 -25 -31 -35 -43 -47 -57 -61 "
    "-72 -78 -90 -97 -106 -110 -119 -123 -133 -135 -145 -147 -157 -159 -167 -170 -178 -179 -187 -189 -197 -197 -206 -205 "
    "-213 -213 -221 -220 -226 -224 -210 -214 -196 -199 -183 -187 -172 -173 -160 -160 -147 -147 -133 -53 30 30 30 30 30 30 "
    "30 30 30 13 -14 -13 -4 -4 0 0 -2 -2 -3 -4 -4 -5 -5 -5 -4 -5 -3 -4 -2 -2 0 0 4 4 10 10 45 92 100 100 109 110 125 131 "
    "149 152 170 173 192 194 213 213 234 233 253 252 273 269 291 287 307 303 324 319 338 333 339 332 298 294 261 260 228 58 "
    "30 30 30 30 30 30 30 30 30 30 30 30 0 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -296 -370 -459 -465 "
    "-466 -470 -446 -445 -428 -424 -413 -407 -403 -395 -397 -386 -365 -353 -265 -250 -178 -139 -30 -30 -30 -30 -30 -30 18 "
    "72 104 111 140 144 169 172 195 197 216 215 234 230 247 241 256 248 261 252 264 262 281 281 301 300 296 294 270 269 243 "
    "243 217 216 190 188 163 162 118 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -90 -136 -153 -153 -168 -167 -174 -172 -166 -164 "
    "-157 -152 -143 -139 -127 -122 -110 -104 -90 -88 -74 -70 -57 -55 -42 -39 -26 -25 -12 -10 2 3 17 16 29 29 42 42 56 52 68 "
    "66 80 76 81 75 60 54 38 34 20 17 6 3 -8 -7 -18 -16 -24 -22 -28 -25 -30 -26 -30 -23 -27 -19 -23 -14 -16 -6 -7 4 3 13 5 "
    "13 1 7 6 11 31 34 55 55 74 72 89 85 100 96 108 100 110 102 111 100 106 95 104 98 107 102 112 107 99 94 82 79 18 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 21 21 18 19 16 17 15 15 14 13 12 12 11 11 10 9 9 9 "
    "0 16 6 -4 -59 -58 -61 -61 -62 -62 -63 -63 -65 -63 -66 -64 -70 -72 -78 -78 -84 -85 -89 -89 -94 -93 -97 -97 -99 -98 -102 "
    "-101 -102 -101 -102 -101 -101 -99 -101 -96 -99 -93 -95 -91 -92 -87 -90 -86 -91 -86 -92 -88 -95 -92 -100 -97 -105 -104 "
    "-115 -112 -124 -123 -135 -135 -146 -148 -144 -146 -135 -137 -127 -129 -118 -118 -108 -109 -97 -98 -87 -87 -75 -76 -63 "
    "-63 -52 -50 -40 -37 -26 -24 -13 -10 0 5 15 19 31 35 49 57 70 74 87 90 102 103 113 113 121 122 127 126 130 128 130 127 "
    "127 123 122 117 114 106 103 94 89 76 69 57 50 42 36 30 26 21 20 17 16 16 17 20 21 26 30 36 42 50 58 67 78 88 100 114 "
    "127 142 153 167 174 186 190 199 202 208 207 212 209 210 205 203 196 192 22 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 -138 -161 -161 -172 -173 -183 -188 -209 -215 -233 -238 -255 -260 -276 -278 -295 -295 -310 -309 -324 "
    "-322 -334 -331 -327 -323 -300 -295 -272 -267 -243 -236 -211 -86 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 -30 "
    "-71 -73 -73 -61 -62 -50 -51 -41 -40 -30 -30 -20 -20 -9 -10 1 0 10 10 20 20 29 29 39 38 48 48 58 58 69 69 65 30 30 30 "
    "30 30 30 30 98 123 138 138 152 151 165 166 180 182 197 198 217 217 235 237 241 240 227 228 213 214 202 201 190 190 179 "
    "180 168 171 160 162 154 155 146 148 138 139 129 131 120 120 110 110 100 99 88 87 77 75 64 61 52 48 37 33 24 18 6 2 -10 "
    "-14 -23 -27 -35 -37 -44 -45 -50 -52 -55 -55 -57 -57 -59 -56 -58 -53 -54 -49 -48 -42 -41 -34 -31 -24 -21 -17 -15 -10 -9 "
    "-5 -5 -1 -2 0 0 1 -1 2 -3 -1 -5 -5 -8 -10 -15 -16 -21 -24 -30 -34 -36 -37 -39 -38 -39 -40 -42 -42 -45 -44 -47 -47 -50 "
    "-50 -52 -55 -55 -57 -61 -61 -64 -65 -68 -70 -72 -75 -77 -81 -81 -84 -86 -86 -89 -90 -92 -93 -94 -95 -96 -97 -99 -99 "
    "-99 -101 -101 -102 -102 -103 -102 -103 -102 -104 -101 -104 -101 -107 -106 -110 -111 -114 -113 -117 -115 -116 -114 -116 "
    "-113 -113 -110 -110 -105 -105 -99 -98 -92 -90 -84 -80 -3 0 -22 -30 -26 -26 -23 -22 -18 -18 -15 -14 -11 -10 -6 -6 -3 -2 "
    "2 2 8 9 17 17 29 28 41 42 56 1 0 0 82 133 160 165 192 197 222 226 252 254 280 282 306 308 333 331 356 353 377 374 395 "
    "391 371 366 303 295 186 0 0 0 0 0 0 0 0 76 56 55 28 29 3 3 -22 -21 -47 -46 -73 -41 0 0 0 -24 -225 -226 -270 -277 -329 "
    "-335 -396 -401 -438 -442 -419 -422 -394 -395 -367 -366 -339 -336 -308 -304 -276 -201 0 0 0 0 0 0 0 0 0 0 0 0 -18 -50 "
    "-37 -37 -25 -26 -16 -16 -9 -9 -4 -3 -1 -1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1 0 0 0 1 0 1 0 1 0 1 40 78 77 74 71 68 64 60 55 49 42 36 30 25 20 "
    "16 13 8 7 2 0 -2 -5 -6 -8 -9 -11 -11 -11 -12 -11 -12 -11 -9 -9 -6 -6 -3 -1 2 3 1 1 2 1 2 2 1 3 3 3 3 4 4 6 7 6 9 9 11 "
    "11 13 15 15 17 19 20 22 23 24 26 27 28 29 30 32 32 35 34 36 37 38 40 41 40 43 43 45 47 46 47 50 50 50 52 56 58 61 64 "
    "65 68 70 71 72 74 74 75 75 75 76 73 75 73 73 70 70 67 66 63 61 58 55 51 50 47 45 43 41 39 39 36 37 36 35 35 37 34 37 "
    "38 38 39 42 43 46 47 50 53 56 "
)

# target speed, mm/s
CORKSCREW_V= (
    "90828 -103 -90 -77 -65 -53 -41 -30 -19 -8 3 12 22 32 41 50 59 67 76 83 90 98 105 112 118 125 130 136 148 180 212 239 "
    "265 287 307 323 338 347 356 297 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -392 -448 -444 -434 -421 -403 "
    "-382 -356 -327 -292 -255 -213 -168 -118 -64 -15 26 64 99 133 162 191 216 238 259 277 291 304 315 321 326 328 327 323 "
    "316 216 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -97 -516 -522 -540 -539 -553 -545 "
    "-553 -542 -545 -526 -526 -503 -499 -471 -461 -429 -417 -378 -363 -320 -301 -255 -230 -183 -166 -122 -110 -72 -65 -33 "
    "-31 -4 -8 16 5 24 7 19 -2 -7 -15 -24 -5 -52 -44 -104 -91 -153 -142 -202 -154 -194 -142 -190 -133 -176 -110 -161 -96 "
    "-153 -87 -154 -83 -158 -82 -168 -89 -187 -96 -207 -101 -237 -122 116 13 48 423 79 264 82 194 163 128 91 30 14 -37 -49 "
    "-90 -94 -123 -118 -136 -123 -129 -107 -103 -73 -58 -19 4 53 87 145 177 216 234 269 284 316 330 357 366 390 398 416 421 "
    "435 436 447 443 451 443 444 434 430 416 407 387 373 350 255 -330 -335 -348 -356 -366 -372 -382 -383 -389 -392 -391 "
    "-388 -387 -381 -379 -369 -365 -356 -348 -336 -326 -311 -300 -283 -270 -253 -237 -207 -183 -159 -137 -116 -102 -86 -75 "
    "-64 -60 -53 -53 -51 -54 -60 -67 -76 -88 -104 -119 -139 -158 -185 -208 -235 -267 -299 -326 -351 -370 -392 -411 -427 "
    "-441 -459 -478 -490 -507 -520 -532 -541 -551 -560 -567 -574 -575 -574 -574 -572 -567 -563 -558 -552 -545 -541 -546 "
    "-553 -558 -564 -566 -570 -573 -575 -577 -573 -576 -568 -570 -559 -559 -546 -550 -526 -537 -507 -520 -486 -505 -462 "
    "-487 -439 -469 -412 -446 -385 -427 -365 -415 -354 -411 -350 -412 -354 -421 -366 -436 -386 -459 -411 -488 -446 -522 "
    "-512 -523 -469 -314 -405 -262 -457 -242 -435 -225 -412 -232 -387 -238 -371 -244 -360 -250 -302 -260 -309 -266 -210 "
    "-273 -197 -281 -135 -290 -142 -297 -93 -304 -125 -313 -53 -345 -124 -386 -126 -415 -154 -431 -162 -437 -172 -431 -151 "
    "-418 -152 -397 -122 -366 -113 -330 -51 -287 -18 -180 3 -160 -150 -117 -77 -35 0 835 117 712 133 -75 169 -106 31 -57 "
    "183 195 560 510 829 181 1068 151 1039 97 1064 66 946 -80 855 -28 736 -248 630 -95 529 -325 444 -120 365 -314 302 -191 "
    "251 -254 216 -149 192 -87 182 -39 187 116 208 91 244 338 291 302 302 427 310 477 316 516 313 558 303 591 308 621 358 "
    "635 395 654 444 589 525 643 694 605 629 470 570 424 507 370 449 330 402 298 363 275 333 258 312 253 300 253 299 263 "
    "306 283 327 312 356 353 394 403 445 464 507 539 588 625 668 701 737 768 796 823 845 865 881 895 900 893 862 884 850 "
    "879 829 852 798 805 744 742 673 656 580 573 514 506 453 449 402 401 361 361 -281 -288 -312 -302 -319 -304 -315 -295 "
    "-299 -278 -273 -247 -238 -207 -193 -160 -137 -103 -75 -38 -14 13 32 53 65 79 88 95 99 100 99 95 89 76 66 47 30 1 -19 "
    "-57 -82 -126 -158 -207 -243 -293 -316 -359 -372 -416 -424 -463 -468 -502 -500 -533 -524 -556 -541 -569 -550 -578 -552 "
    "-578 -547 -571 -537 -558 -520 -541 -498 -517 -478 -517 -497 -536 -513 -550 -526 -562 -534 -568 -536 -571 -528 -562 "
    "-515 -550 -496 -534 -475 -514 -452 -490 -424 -467 -397 -438 -367 -410 -332 -373 -298 -344 -269 -321 -249 -305 -239 "
    "-297 -236 -296 -240 -305 -254 -321 -280 -351 -335 -344 -284 -141 -236 -133 -320 -162 -342 -168 -344 -178 -341 -191 "
    "-335 -205 -331 -215 -329 -224 -327 -233 -327 -239 -240 -245 -259 -250 -239 -252 -183 -254 -169 -256 -59 -254 38 -270 "
    "-7 -291 8 -306 18 -316 167 -321 323 -321 325 -316 329 -220 334 -210 344 -134 360 -38 382 43 407 185 440 245 499 414 "
    "579 544 640 759 687 924 722 1044 740 593 751 1046 1310 1294 1359 1136 1230 996 1084 838 917 663 727 468 511 244 264 13 "
    "41 -179 -147 -332 -293 -446 -403 -522 -473 -561 -507 -570 -510 -546 -481 -495 -427 -418 -344 -316 -236 -192 -103 -42 "
    "48 89 148 185 235 268 310 340 374 400 425 447 466 480 493 502 506 509 507 501 493 479 462 440 415 385 350 314 294 286 "
    "275 266 257 249 242 234 229 223 219 214 211 208 208 204 205 205 206 207 210 212 217 222 227 233 240 141 -264 -267 -269 "
    "-272 -272 -273 -271 -269 -267 -261 -257 -251 -244 -237 -229 -219 -210 -200 -189 -177 -168 -153 -141 -126 -112 -96 -79 "
    "-58 -40 -23 -4 9 24 35 48 55 66 71 78 81 88 84 89 84 87 76 79 64 65 47 47 24 21 -3 5 -9 3 -12 1 -18 -2 -22 -7 -29 -11 "
    "-36 -17 -46 -23 -56 -32 -66 -41 -78 -50 -92 -61 -105 -75 -121 -92 -139 -108 -155 -123 -172 -141 -188 -170 -185 -148 "
    "-100 -136 -100 -173 -106 -177 -105 -177 -103 -178 -100 -177 -97 -175 -92 -173 -88 -171 -89 -175 -84 -179 -86 -182 -80 "
    "-181 -75 -182 -71 -175 -59 -173 -62 -170 -64 -162 -64 -159 -63 -149 -62 -139 -58 -137 -51 -120 -28 51 -9 -52 4 292 10 "
    "408 12 548 57 541 34 54 -23 514 -47 94 -80 457 80 123 -163 369 221 308 -191 263 91 -508 -342 -498 -374 177 440 543 681 "
    "757 637 673 502 569 407 481 327 402 260 333 203 273 153 221 109 169 37 69 -50 -18 -122 -89 -177 -144 -217 -182 -244 "
    "-207 -255 -218 -255 -214 -240 -199 -212 -170 -173 -129 -124 -76 -61 -10 12 46 50 76 81 104 112 132 140 159 165 182 189 "
    "206 211 229 235 251 258 273 280 295 299 316 322 335 341 356 371 405 425 458 477 506 522 548 561 585 595 615 622 637 "
    "642 654 654 662 658 662 653 562 396 385 372 357 338 322 321 318 318 316 316 313 313 311 311 309 307 307 305 305 303 "
    "302 300 300 298 298 296 295 294 293 292 291 291 305 302 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 -22 -525 -506 -484 -456 -424 -388 -347 -302 -252 -198 -140 -81 -29 18 62 101 138 171 201 228 250 271 "
    "286 300 309 315 317 316 311 302 258 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -33 -192 -190 -188 -184 -176 -166 -155 "
    "-141 -126 -107 -86 -65 -39 -13 11 27 44 59 73 85 98 109 119 128 136 144 149 155 158 162 163 41 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -184 -336 -333 -330 -328 -324 -318 -313 -307 "
    "-299 -293 -284 -275 -266 -256 -236 -205 -182 -158 -138 -124 -110 -101 -94 -91 -91 -94 -99 -110 -121 -137 -154 -177 "
    "-200 -227 -258 -290 -326 -364 -405 -447 -494 -542 -599 -648 -695 -733 -771 -799 -825 -845 -861 -869 -879 -876 -879 "
    "-867 -865 -844 -836 -807 -795 -759 -743 -700 -681 -630 -609 -552 -531 -479 -478 -432 -437 -391 -402 -357 -375 -329 "
    "-353 -309 -337 -294 -328 -286 -323 -284 -325 -287 -334 -295 -348 -314 -367 -358 -388 -377 -346 -357 -316 -362 -305 "
    "-350 -293 -340 -285 -332 -276 -325 -271 -320 -264 -317 -262 -312 -260 -312 -260 -311 -257 -313 -261 -314 -262 -317 "
    "-264 -319 -264 -316 -263 -317 -259 -313 -250 -308 -243 -298 -228 -285 -218 -268 -220 -257 -221 -238 -221 -219 -221 "
    "-218 -218 281 -215 538 165 536 206 535 344 529 370 522 334 512 420 500 246 486 477 468 266 440 423 407 388 372 351 332 "
    "312 292 265 237 209 186 161 139 140 102 126 73 120 50 129 35 137 49 152 64 168 103 193 127 224 167 266 215 315 267 355 "
    "305 385 337 422 367 449 395 475 423 497 446 520 470 540 484 555 503 568 514 577 513 575 528 572 565 595 624 602 629 "
    "582 632 595 641 602 639 603 641 604 640 605 641 605 639 606 640 606 638 605 636 604 632 604 630 617 661 660 698 696 "
    "725 723 745 742 756 748 755 746 746 518 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -53 -353 -356 -356 -356 -358 -356 -358 "
    "-359 -361 -362 -364 -365 -375 -388 -402 -414 -424 -432 -438 -444 -444 -448 -446 -446 -443 -441 -433 -427 -420 -411 "
    "-400 -389 -377 -364 -348 -334 -316 -299 -279 -259 -235 -213 -191 -175 -158 -144 -132 -123 -114 -108 -105 -101 -101 "
    "-103 -106 -111 -119 -129 -139 -151 -166 -182 -201 -220 -242 -266 -292 -322 -352 -381 -405 -426 -447 -461 -474 -484 "
    "-490 -494 -496 -492 -491 -480 -474 -456 -450 -425 -414 -383 -372 -332 -321 -273 -262 -209 -190 -122 -110 -46 -45 15 4 "
    "59 36 89 52 99 53 94 35 72 0 32 -51 -27 -120 -105 -206 -200 -310 -308 -426 -435 -470 -443 -344 -350 -51 -351 -76 -394 "
    "-108 -194 -149 -69 -193 106 -239 265 -291 454 -344 560 -259 488 6 407 365 318 723 167 824 -32 64 -183 -119 -304 247 "
    "194 311 288 75 110 -167 -16 -251 -75 -276 -89 -258 -63 -206 -6 -119 83 2 203 145 330 274 440 386 534 485 611 563 672 "
    "622 714 661 734 679 731 671 704 635 647 567 561 469 443 342 298 184 126 12 -40 -137 -178 -259 -289 -353 -371 -420 -427 "
    "-460 -455 -475 -460 -463 -439 -430 -520 -686 -643 -594 -542 -484 -423 -357 -287 -213 -126 153 204 252 262 310 315 366 "
    "364 418 407 466 443 509 467 548 474 581 471 589 505 619 627 633 649 618 678 693 803 851 945 988 1067 1104 1170 1197 "
    "1250 1269 1306 1312 1335 1328 826 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -228 -504 -461 "
    "-411 -357 -301 -294 -302 -306 -310 -310 -309 -306 -300 -292 -282 -271 -257 -241 -224 -204 -183 -159 -134 -106 -78 -45 "
    "-13 23 60 100 141 186 252 336 414 486 552 612 666 715 757 792 822 274 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -248 -448 -408 -366 -359 -362 -363 -364 -363 -362 -359 -355 -351 -346 -339 -331 -323 "
    "-565 -650 -639 -624 -612 -593 -582 -548 -519 -484 -453 -418 -388 -350 -315 -273 -239 -200 -170 -135 -106 -74 -46 -17 5 "
    "21 27 35 46 40 433 406 421 410 410 403 392 385 368 358 336 323 296 280 258 247 229 221 206 202 193 67 -314 -315 -325 "
    "-322 -328 -323 -324 -314 -310 -298 -285 -260 -238 -209 -185 -151 -123 -80 -44 -7 24 56 78 105 121 141 150 174 194 219 "
    "231 235 225 216 200 186 162 139 109 84 42 10 -38 -75 -121 -146 -180 -204 -234 -252 -283 -295 -321 -330 -354 -355 -375 "
    "-372 -390 -384 -398 -389 -401 -389 -396 -383 -389 -371 -374 -354 -356 -331 -330 -307 -311 -290 -298 -281 -293 -280 "
    "-294 -286 -304 -298 -320 -318 -343 -345 -372 -377 -408 -418 -455 -471 -499 -518 -529 -546 -544 -605 -614 -662 -659 "
    "-699 -690 -730 -714 -753 -701 -702 -647 -645 -590 -583 -524 -519 -452 -448 -368 -370 -280 125 822 454 800 691 -163 "
    "-474 -522 -566 -615 -654 -660 -658 -656 -655 -651 -645 -643 -636 -632 -625 -618 -608 -601 -585 -580 -561 -559 -532 "
    "-535 -505 -510 -475 -492 -453 -478 -434 -466 -420 -457 -410 -452 -403 -452 -401 -455 -405 -462 -417 -476 -433 -489 "
    "-438 -477 -442 -468 -437 -390 -367 -237 -312 -129 -275 -112 -262 -117 -259 -123 -262 -130 -263 -137 -280 -144 -290 "
    "-146 -283 -152 -288 -161 -307 -223 -363 -273 -382 -222 -373 -172 -339 -141 -32 -130 -372 -126 1195 1236 1292 2794 2919 "
    "2121 -454 -511 -553 -582 -584 -647 -710 -705 -643 -155 -325 -165 1064 -190 988 406 882 -22 801 5 735 39 663 418 597 "
    "224 540 626 485 606 443 753 407 752 388 773 380 823 412 905 547 1038 957 1187 1006 1110 1066 1131 1185 1069 1099 907 "
    "993 627 834 475 764 366 666 -238 -98 -262 -129 -104 -169 -140 -217 -9 -270 50 -334 31 -388 -2 -276 -50 -249 -87 -210 "
    "-112 162 -131 157 0 212 130 160 146 140 220 194 285 260 351 335 428 419 494 476 543 527 588 574 628 617 664 654 696 "
    "687 723 715 744 363 -75 -77 -71 -73 -71 -66 -63 -58 -56 -45 -35 -7 29 44 83 39 18 11 41 28 58 41 68 46 74 47 72 39 65 "
    "27 54 6 35 -22 11 -54 -15 -96 -45 -128 -88 -178 -126 -173 -132 -192 -239 -254 -296 -261 -316 -247 -305 -224 -315 -220 "
    "-323 -212 -326 -196 -327 -164 -307 -108 -280 -112 -286 -140 -309 -165 -248 -187 -12 324 -123 -309 -245 -331 -253 -328 "
    "-252 -324 -247 -315 -236 -305 -229 -289 -211 -268 -196 -249 -173 -232 -165 -221 -158 -210 -154 -202 -150 -195 -145 "
    "-191 -141 -183 -143 -181 -140 -180 -146 -179 -146 -180 -152 -183 -162 -187 -166 -195 -170 -179 -153 -165 -143 -157 "
    "-145 -157 -147 -225 -156 -173 -58 680 1010 862 1052 601 602 546 519 487 456 420 384 345 138 263 100 174 83 95 29 26 -5 "
    "-34 -58 -82 -86 -119 -94 -145 -97 -163 -84 -168 -66 -165 -35 -151 0 -127 48 -73 99 -22 126 7 143 31 162 52 176 72 185 "
    "88 196 102 204 112 207 117 210 125 202 125 164 147 175 215 173 201 123 170 93 139 69 115 49 96 34 84 26 73 22 71 22 72 "
    "28 79 38 89 53 105 73 123 99 148 127 175 144 182 155 191 167 202 181 216 199 233 218 254 244 277 273 304 304 334 337 "
    "365 373 399 411 436 450 478 108 -2 28 60 86 113 134 157 175 191 204 216 224 231 234 236 235 230 224 214 204 188 172 "
    "152 129 104 75 46 21 9 -3 -9 -20 -24 -36 -38 -49 -49 -60 -58 -73 -72 -90 -84 -101 -94 -112 -101 -120 -106 -125 -108 "
    "-129 -106 -129 -106 -136 -110 -144 -115 -150 -121 -156 -123 -163 -127 -170 -131 -176 -136 -183 -141 -189 -146 -195 "
    "-151 -201 -156 -208 -160 -213 -166 -220 -168 -220 -169 -222 -174 -228 -182 -237 -193 -251 -209 -267 -230 -285 -260 "
    "-264 -214 -144 -203 -156 -255 -165 -263 -170 -270 -174 -280 -176 -277 -168 -276 -161 -274 -153 -271 -146 -270 -137 "
    "-269 -128 -269 -139 -270 -154 -272 -168 -277 -183 -283 -201 -291 -216 -306 -232 -190 -245 -104 -254 -68 -263 76 -273 "
    "316 -285 388 -1 359 132 327 91 294 231 257 323 217 387 175 398 132 372 87 343 27 293 -46 247 -110 209 -137 185 -144 "
    "144 -207 -18 -250 24 162 160 216 95 183 60 166 59 170 76 188 107 223 141 230 143 226 150 229 161 235 174 245 190 258 "
    "211 275 233 294 259 316 287 341 317 369 352 400 389 433 428 476 500 563 585 642 660 709 725 764 776 806 813 835 835 "
    "850 844 850 835 833 810 798 766 745 702 670 619 575 515 473 426 391 349 320 282 258 227 207 183 168 151 141 2 -533 "
    "-535 -529 -526 -511 -503 -485 -469 -447 -427 -399 -373 -342 -321 -307 -299 -287 -279 -268 -260 -253 -246 -240 -233 "
    "-229 -225 -220 -218 -214 -212 -212 -209 -210 -210 -210 -211 -215 -217 -221 -226 -223 -198 -175 -156 -139 -126 -117 "
    "-109 -106 -105 -107 -113 -122 -135 -149 -167 -189 -213 -240 -271 -303 -340 -376 -418 -461 -506 -554 -604 -663 -722 "
    "-770 -817 -855 -889 -915 -940 -953 -968 -973 -977 -973 -971 -959 -947 -929 -912 -887 -866 -835 -807 -773 -742 -703 "
    "-668 -627 -599 -578 -564 -546 -533 -520 -509 -498 -491 -480 -477 -469 -466 -460 -458 -448 -449 -436 -444 -424 -440 "
    "-418 -440 -412 -444 -412 -450 -412 -448 -397 -440 -388 -440 -387 -446 -393 -457 -408 -476 -433 -503 -469 -539 -515 "
    "-587 -577 -645 -651 -642 -575 -352 -457 -280 -503 -244 -463 -237 -425 -248 -416 -259 -401 -266 -335 -269 -121 -272 5 "
    "-271 209 -268 396 -262 489 -253 642 -242 745 -198 758 -65 777 178 798 288 825 235 864 1569 1801 2024 2065 1802 1840 "
    "1434 1646 1208 1517 1065 1429 964 1322 878 1227 804 1144 756 1069 718 1001 706 965 722 947 772 938 808 924 831 906 839 "
    "882 835 850 816 812 785 765 740 713 686 658 632 605 580 555 527 486 443 400 362 325 292 262 234 209 187 169 152 139 "
    "129 123 118 116 119 123 131 142 156 172 192 215 241 269 298 324 345 368 387 406 422 436 450 460 469 477 481 485 486 "
    "484 481 476 468 458 446 430 413 393 371 346 319 292 276 264 249 237 106 0 0 -39 -105 -110 -117 -122 -126 -130 -134 "
    "-136 -139 -140 -141 -142 -141 -141 -139 -137 -135 -132 -129 -144 -161 -177 -190 -201 -209 -217 -221 -224 -224 -222 "
    "-218 -213 -205 -196 -183 -170 -154 -137 -117 -96 -72 -46 -20 11 41 75 119 168 214 255 295 329 360 388 411 432 447 460 "
    "468 472 472 468 460 207 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -104 -313 -306 -296 -283 -267 -247 -224 -198 "
    "-168 -136 -101 -63 -42 -26 -12 3 16 29 42 53 65 75 84 95 103 111 119 125 132 138 143 148 152 155 157 160 161 163 162 "
    "174 21 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 -174 -320 -319 -315 -311 -304 -295 -286 -273 -261 -245 -229 -211 -191 -169 -147 "
)

# centre-line heading, 1e-5 rad (unwrapped)
CORKSCREW_HD= (
    "0 650 650 650 650 650 650 651 650 660 650 650 650 650 650 650 650 650 650 651 650 650 650 650 650 660 650 650 650 650 "
    "650 651 647 120 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 37 1160 1160 1150 1160 1150 1160 1160 "
    "1151 1160 1160 1150 1160 1151 1160 1160 1150 1160 1150 1160 1160 1151 1160 1150 1160 1160 1150 1160 1151 1160 1160 "
    "1150 1160 1150 1161 1159 1151 1151 827 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 134 2671 3051 3060 3059 3030 3020 3021 3028 2990 2981 2991 2988 2960 "
    "2951 2960 2949 2920 2920 2921 2919 2890 2890 2891 2888 2860 2851 2860 2849 2831 2830 2830 2819 2800 2791 2799 2790 "
    "2770 2770 2770 2749 2741 2740 2740 2729 2710 2711 2710 2699 2681 2689 2680 2670 2660 2651 2659 2640 2630 2630 2629 "
    "2611 2609 2601 2498 650 0 0 0 0 0 0 33 766 4170 4170 4152 4009 3831 3830 3817 3607 3541 3548 3507 3301 3300 3295 3202 "
    "3081 3091 3081 2938 2900 2890 2880 2731 2730 2727 2665 2590 2580 2584 2478 2451 2449 2434 2340 2330 2327 2277 2230 "
    "2220 2216 2148 2121 2130 2114 2030 2031 2028 1997 1950 1950 1947 1899 1870 1870 1866 1801 1809 1799 1777 1731 1739 "
    "1650 504 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -48 -672 -949 "
    "-939 -916 -860 -860 -865 -790 -790 -787 -749 -740 -728 -709 -689 -680 -677 -640 -630 -638 -610 -600 -598 -580 -569 "
    "-560 -558 -540 -530 -529 -519 -500 -510 -498 -480 -480 -478 -451 -460 -458 -441 -440 -439 -429 -420 -420 -419 -400 "
    "-400 -399 -390 -389 -380 -380 -370 -380 -368 -351 -360 -359 -350 -340 -350 -339 -330 -331 -338 -320 -320 -320 -319 "
    "-311 -310 -309 -300 -301 -308 -290 -290 -290 -290 -289 -280 -280 -281 -279 -270 -270 -270 -269 -260 -261 -268 -251 "
    "-259 -251 -259 -250 -250 -240 -250 -240 -240 -240 -240 -236 -183 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 -130 -1497 -2261 -2269 -2260 -2260 -2251 -2260 -2260 -2250 -2250 -2251 -2250 -2249 -2241 -2250 -2240 "
    "-2240 -2241 -2240 -2239 -2231 -2240 -2230 -2230 -2231 -2230 -2229 -2221 -2230 -2220 -2220 -2221 -2220 -2219 -2210 "
    "-2212 -2219 -2211 -2220 -2211 -2219 -2210 -2211 -2209 -2201 -2209 -2202 -2209 -2199 -2192 -2200 -2200 -2199 -2192 "
    "-2199 -2190 -2191 -2189 -2181 -2189 -2182 -2189 -2180 -2180 -2181 -2180 -2179 -2172 -2179 -2170 -2170 -2171 -2170 "
    "-1979 -243 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 -93 -818 -1301 -1300 -1300 -1302 -1321 -1321 -1329 -1321 -1332 -1341 -1350 -1351 -1350 "
    "-1352 -1372 -1380 -1380 -1380 -1382 -1393 -1410 -1409 -1401 -1413 -1430 -1430 -1432 -1438 -1434 -1462 -1469 -1461 "
    "-1469 -1466 -1498 -1492 -1500 -1499 -1495 -1531 -1530 -1530 -1530 -1534 -1562 -1569 -1560 -1561 -1574 -1601 -1600 "
    "-1600 -1600 -1600 -1601 -1600 -1600 -1608 -1663 -1679 -1671 -1686 -1725 -1762 -1769 -1763 -1790 -1861 -1859 -1851 "
    "-1872 -1953 -1969 -1960 -1970 -2038 -2089 -2080 -2015 -1377 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -7 -101 -389 -381 -389 -381 -390 -389 -382 -388 -382 "
    "-388 -382 -388 -382 -390 -388 -382 -389 -381 -389 -381 -389 -381 -389 -381 -390 -389 -382 -388 -382 -388 -382 -388 "
    "-382 -390 -388 -382 -388 -382 -389 -381 -389 -381 -389 -381 -390 -389 -382 -388 -382 -388 -382 -388 -382 -390 -388 "
    "-382 -388 -382 -389 -381 -389 -381 -389 -381 -390 -389 -381 -389 -382 -388 -382 -388 -382 -390 -388 -382 -388 -382 "
    "-388 -382 -389 -381 -389 -381 -390 -389 -381 -389 -382 -388 -382 -369 -218 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 238 1308 1390 1392 1404 1422 "
    "1428 1426 1452 1462 1469 1467 1502 1509 1502 1517 1550 1551 1554 1574 1590 1592 1606 1632 1640 1642 1659 1699 1690 "
    "1696 1726 1750 1748 1752 1800 1802 1810 1822 1870 1868 1868 1906 1932 1939 1941 1994 2009 2002 2025 2089 2080 2082 "
    "2088 2081 2082 2073 1994 1971 1970 1951 1870 1871 1864 1829 1780 1780 1769 1716 1698 1693 1684 1621 1620 1618 1599 "
    "1550 1550 1543 1506 1490 1488 1473 1438 1430 1428 1413 1378 1370 1368 1353 1320 1322 1322 1289 1278 1272 1270 1232 "
    "1238 1229 1214 1192 1198 1186 1169 1158 1152 1152 1120 1120 1119 1106 1088 1082 1086 1066 1052 1059 1046 1030 1028 "
    "1020 1016 1000 999 990 986 970 970 966 948 942 949 936 922 928 858 487 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 521 2372 2978 2973 2980 2978 "
    "2973 2978 2973 2980 2978 2973 2980 2978 2973 2978 2973 2980 2978 2973 2980 2978 2973 2978 2972 2981 2978 2973 2978 "
    "2972 2981 2931 2105 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 252 1010 1040 1040 1043 1048 1040 1040 1040 1040 1040 1040 1040 1041 1040 1040 "
    "1040 1040 1040 1040 1041 1042 1048 1040 1040 826 149 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 67 260 260 "
    "260 260 260 260 260 260 261 260 260 260 260 260 260 260 260 260 260 260 260 260 260 263 267 260 260 260 260 260 260 "
    "260 260 260 260 260 260 260 260 261 260 260 260 260 260 260 260 260 260 260 260 260 260 260 260 260 260 260 260 260 "
    "260 260 260 260 260 260 260 260 260 261 262 268 244 146 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 -8 -79 -210 -208 -203 -210 -210 -210 -210 -207 -203 -210 -210 -210 -207 -203 -210 -210 "
    "-210 -207 -203 -210 -210 -210 -210 -207 -203 -210 -210 -210 -207 -203 -210 -210 -141 87 208 202 210 210 210 208 203 "
    "210 210 210 210 207 203 210 210 210 207 203 210 210 210 210 207 203 210 210 210 207 203 210 210 210 210 207 203 210 "
    "210 210 208 202 210 210 210 208 203 210 210 210 193 107 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -85 -674 -1600 -1600 -1557 -1417 -1344 "
    "-1347 -1290 -1167 -1163 -1147 -1072 -1028 -1023 -997 -920 -921 -908 -865 -827 -823 -813 -767 -757 -747 -725 -693 -698 "
    "-547 -148 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 855 "
    "2924 3157 3178 3267 3331 3333 3398 3531 3530 3570 3688 3754 3769 3858 4007 4004 4072 4238 4297 4324 4471 4631 4630 "
    "4631 4630 4631 4704 5058 5484 5487 5748 6468 6727 6789 7479 8694 8701 7312 2900 0 0 0 0 0 0 0 0 0 0 0 -40 -2239 -6944 "
    "-6948 -6715 -6077 -5784 -5722 -5382 -4960 -4961 -4792 -4396 -4341 -4262 -4019 -3861 -3845 -3704 -3471 -3473 -3402 "
    "-3209 -3160 -3126 -3004 -2897 -2894 -2828 -2670 -2671 -2632 -2529 -2480 -2471 -2406 -2314 -2317 -1691 -233 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 -124 -544 -870 -867 -863 -870 -867 -863 -870 -871 -866 "
    "-864 -870 -870 -867 -863 -870 -870 -867 -864 -870 -867 -863 -870 -870 -867 -863 -871 -870 -867 -863 -870 -867 -863 "
    "-870 -870 -867 -864 -756 -128 690 693 713 740 743 760 787 800 810 843 870 873 903 947 944 976 1033 1043 1073 1130 1154 "
    "1180 1246 1300 1310 1382 1491 1487 1558 1724 1733 1813 1999 2081 1817 860 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 179 819 1383 1390 1390 1387 1380 1384 1387 1380 1380 1380 1380 1377 1374 1377 1373 1377 1370 1370 1374 1377 1370 "
    "1367 1363 1367 1363 1367 1364 1367 1360 1357 1353 1360 1361 1356 1354 1357 1353 1357 1350 1350 1350 1351 1350 1347 "
    "1343 1347 1344 1346 1340 1341 1340 1340 1340 1340 1340 1337 1330 1334 1337 1330 1333 1337 1330 1334 1337 1330 1330 "
    "1330 1330 1331 1330 1326 1324 1327 1323 1327 1320 1324 1327 1316 1314 1320 1320 1320 1317 1314 1317 1310 1313 1317 "
    "1310 1310 1311 1310 1306 1304 1310 1307 1300 1304 1306 1301 1300 1300 1300 1300 1300 1301 1296 1294 1297 1293 1297 "
    "1290 1290 1290 1291 1290 1290 1290 1287 1283 1287 1284 1227 725 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 -400 -1329 -1736 -1734 -1740 -1737 -1738 -1750 -1750 -1746 -1744 -1751 -1754 -1763 -1767 -1760 "
    "-1760 -1761 -1767 -1777 -1770 -1774 -1776 -1774 -1784 -1787 -1784 -1790 -1786 -1788 -1800 -1801 -1800 -1800 -1800 "
    "-1804 -1810 -1814 -1817 -1810 -1810 -1810 -1811 -1814 -1816 -1810 -1818 -1827 -1824 -1826 -1824 -1830 -1834 -1840 "
    "-1841 -1840 -1840 -1844 -1850 -1854 -1857 -1850 -1858 -1866 -1864 -1867 -1864 -1870 -1874 -1880 -1880 -1881 -1880 "
    "-1884 -1894 -1896 -1894 -1897 -1457 -461 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 903 3349 4991 4986 4985 4991 4990 5080 5211 5215 5216 5215 5217 5259 5388 5466 5465 5467 5464 5467 "
    "5465 5466 5461 5465 5466 5465 5455 5422 5411 5414 5417 5411 5406 5385 5360 5365 5367 5360 4992 2632 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
    "0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 "
)

# ---- END GENERATED DATA ----


# ================ MAIN ================
if __name__ == "__main__":
    C= Client()   # port from -p/--port (default 3001)
    logger= TelemetryLogger(C.logFile) if C.logFile else None
    try:
        step_i, skipped, late= 0, 0, False
        for step in range(C.maxSteps,0,-1):
            C.get_servers_input()
            if C.so is None:   # server ended the race
                break
            t0= time.time()
            drive(C)
            # The server waits only ~10 ms for a reply and then keeps the old controls; the late reply stays queued
            # there and every later tick would run on stale controls. One reply left out empties the queue (harmless
            # when it is already empty): after a hiccup, and once a second in case a delay went unnoticed.
            late= late or C.late > 0 or time.time() - t0 > 0.008
            step_i+= 1
            if (late and step_i - skipped > 5) or step_i - skipped >= 50:
                skipped, late= step_i, False
            else:
                C.respond_to_server()
            if logger is not None and C.so is not None:
                logger.log(C.S.d, C.R.d)
    finally:
        # Runs on normal end, server shutdown and Ctrl+C alike.
        if logger is not None:
            logger.close()
    C.shutdown()
