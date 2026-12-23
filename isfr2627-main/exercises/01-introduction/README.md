# 01 — Drive a square, then ask whether you believe the robot

## Eerste oplossing — lokaal uitvoeren (Windows)

`main.py` bevat nu een eerste oplossing voor beide delen. Deel A meet de
voortgang per zijde met odometrie, stuurt de rijrichting bij en maakt vier
rechterbochten op basis van yaw. Hoeken worden relatief aan de beginrichting
gekozen, ook wanneer yaw over de grens van -pi/pi gaat. Bij een fout of een
overschreden bewegingsbudget volgt een stopcommando. Deel B bewaart de
BGRA-cameraopname als PNG en print daarna de sonarwaarden.

Start vanuit de repositorymap, met de juiste wereld draaiend en een gebouwde
`isfr_bridge`-controller. De Windows-controller is op 28 november 2026 in deze
checkout gebouwd; ook het laden van de Webots- en ZeroMQ-DLL's is gecontroleerd.
Herlaad de wereld na de eerste build, zodat Webots de nieuwe controller start.

Opnieuw bouwen indien nodig, vanuit de repositorymap:

```powershell
powershell -ExecutionPolicy Bypass -File scripts/build-bridge.ps1
```

Dit script gebruikt de compiler van Webots en downloadt vastgelegde
[MSYS2-pakketten](https://packages.msys2.org/packages/mingw-w64-x86_64-zeromq),
met SHA256-controle. De bibliotheken staan lokaal naast de controller; er wordt
niets in de Webots-installatie vervangen. Voor een andere installatiemap geef
je `-WebotsHome 'D:\Webots'` mee.

Bij `BridgeError: isfr_bridge unreachable`: herlaad de juiste wereld, druk op
Play en controleer de Webots-console op controllerfouten. De simulatie moet
draaien voordat je Python start. Alleen Pause/Play na een ontbrekende controller
is mogelijk niet voldoende: de wereld moet de nieuwe executable opnieuw laden.

```powershell
$env:PYTHONPATH = (Get-Location).Path
# Eerst isfr_motor_test.wbt openen en de simulatie starten:
.\.venv\Scripts\python exercises/01-introduction/main.py --part a

# Daarna isfr_devices.wbt openen en de simulatie starten:
.\.venv\Scripts\python exercises/01-introduction/main.py --part b --out exercises/01-introduction/frame.png
```

Lokale controles zonder Webots:

```powershell
.\.venv\Scripts\python -m pytest exercises/01-introduction/test_introduction.py -q
.\.venv\Scripts\python -m ruff check exercises/01-introduction/main.py exercises/01-introduction/test_introduction.py
```

Op 28 november 2026: **12 tests geslaagd**, Ruff geslaagd. De tests controleren
de rijlogica met een ideale robot, foutafhandeling en het wegschrijven van een
synthetisch camerabeeld. Ze bewijzen geen fysieke nauwkeurigheid in Webots.
De lokale `.venv` bevat alleen de dependencies voor deze controles; de volledige
cursusomgeving is hiermee nog niet geïnstalleerd.

Nog te meten in Webots: het zichtbare vierkant, een sluitfout onder 0,3 m,
echte begin-/eindpositie uit `Tiago.translation`, het blikje in de PNG en een
veranderende sonarwaarde. Bewaar de eerste sluitfout voordat je instellingen
aanpast. De casterwielen en wielslip kunnen nog aanpassingen vereisen; pauzeren
tussen manoeuvres garandeert niet dat de casterwielen goed uitgelijnd zijn.
De oorspronkelijke opdracht en Self Check staan hieronder.

Drive TIAGo's base around a closed square, log the pose at each corner, and
compare where the robot thinks it ended up with where it started. Then look
at the Webots window and see whether it actually got back.

## Task

**Part A — `webots/worlds/isfr_motor_test.wbt`.** TIAGo on a bare floor.
Implement `drive_square()` and `closure_error()` in `main.py`. Drive four
sides of one metre and four right turns, recording `robot.pose()` at the
start and after each corner.

There is no `turn_to(angle)`. The base API is `drive(linear, angular)` and
`sleep()`, so how you turn ninety degrees is yours to work out.

**Part B — `webots/worlds/isfr_devices.wbt`.** A worktop with a can on it.
Implement `capture_frame()`: save one camera frame as a PNG, then read one
other sensor and print a value.

Use the motor-test world for Part A and the devices world for Part B. The
devices world's worktop is close enough that a four-turn square will hit it,
and a collision looks exactly like a bug in your code.

## Run it

Two processes: Webots running the world, and your script talking to it over
the network. They do not share an environment.

1. Start Webots on the world for the part you are running:

   ```
   source scripts/webots-env.sh
   webots webots/worlds/isfr_motor_test.wbt
   ```

   The first open needs network. Webots R2025a ships no PROTO files and
   fetches them from GitHub, caching them locally; later opens are offline.

2. In a **different** shell, with `scripts/webots-env.sh` never sourced:

   ```
   PYTHONPATH=. python3 exercises/01-introduction/main.py --part a
   ```

   `PYTHONPATH=.` from the repository root is required. `python3
   <script>.py` puts the script's own directory on `sys.path`, not the
   current one, so the bare form fails with `ModuleNotFoundError: No module
   named 'isfr'` no matter where you start it.

## Expected outcome

Part A prints a start pose, an end pose, and a closure error in metres.

Watch the Webots window while it runs. A first attempt will probably not
trace anything you would call a square, and the closure error will be
nowhere near the Self Check's threshold. That is expected, it is not a bug
in your code, and the gap between what you commanded and what the robot did
is the thing this exercise is about. Keep the number your first attempt
produced.

Part B writes a PNG containing the can, and prints a sonar reading.

## What to notice

**The robot does not go where you tell it.** `drive(linear, angular)` sets
wheel velocities. It does not promise a trajectory. Watch which parts of the
path go wrong, and when: the answer is visible in the window, and it is
about the wheels this robot has rather than about your arithmetic.

**`robot.pose()` is partly measured and partly guessed.** The x and y are
integrated from the wheel encoders, so they record how far the wheels
turned, not how far the robot went. When a wheel slips or scrubs, the two
stop being the same thing, and nothing in the API reports that they have.

Yaw is different: it comes from the inertial unit, and in this world it is
exact. Do not carry that lesson to a real robot. The simulated unit has no
noise configured, so Webots hands back the true orientation. A physical IMU
integrates a biased gyroscope, and its heading drifts steadily unless
something with an absolute reference corrects it. Accurate heading is a
property of this simulation, not of inertial units.

So odometry can report a closed loop while the robot is somewhere else on
the floor, and it can report an open one while the robot is home. There is
no sensor in `isfr.robot` that settles it. That is the reason the rest of
this course builds a world model and monitors execution against it.

## Self Check

- [ ] Webots opens the world and the script prints a device count from
      `isfr_bridge`.
- [ ] The robot traces a recognisable square and finishes facing its
      original direction.
- [ ] The script prints the start pose, the end pose, and the closure error
      in metres.
- [ ] The closure error is under 0.3 m.
- [ ] You have read where the robot really finished, and compared it with
      what odometry claimed. Nothing in `isfr.robot` will tell you this, so
      go outside the robot to get it: in the Webots scene tree, select the
      `Tiago` node and read its `translation` field, which is the true
      position in metres. Do it before the run as well, so you have both
      ends. The difference between that distance and the closure error your
      script printed is the number this exercise exists to show you.
- [ ] Part B saves a PNG containing the can, and the file opens.
- [ ] Part B prints a sensor value, and it changes when the robot has moved.
- [ ] Both parts complete with no `BridgeError`.

After the deadline, the instructor's own version of this micro-project appears in
`data/reference/week-01/`, with a note on how it was produced and what to notice about it. Read it
once you are done.
