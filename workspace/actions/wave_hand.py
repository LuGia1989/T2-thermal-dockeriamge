#!/usr/bin/env python3
"""Booster T2 waves hello: B1LocoClient.WaveHand, from booster_robotics_sdk_python.

Asks the robot's motion service for a wave, then follows it until the robot reports it done. On the T2
the wave is a whole-body motion that ends by itself: while it runs, GetTrainedTrajStatus() reports the
motion "2005" (LocoApiId.kWaveHand) running.

First it reads the robot's model, mode and status: it waves only a T2 that stands under its own control
(Prepare, Walking or Soccer mode) and isn't busy with another whole-body motion. Then it asks you to
confirm (--yes doesn't). The SDK's notes wave the T2 from Prepare mode: if the robot refuses the wave
in another mode, --prepare switches it to Prepare first.

Safety: keep the area around the robot clear and the remote controller at hand. The SDK can't stop a
T2 wave: to stop the robot at once, put it in damping with the remote controller (it then can't stand
by itself: support it).

In the container, on the robot:
    python3 /workspace/actions/wave_hand.py --check        # connect, report the robot's state: moves nothing
    python3 /workspace/actions/wave_hand.py                # wave once, after you confirm
    python3 /workspace/actions/wave_hand.py --repeat 3     # three waves, one after the other
From the host: docker exec -it ros2-thermal-allfiles python3 /workspace/actions/wave_hand.py

DDS: domain 0, on --iface: lo on the robot itself (the default; BOOSTER_NET_IF changes it), or from
another computer its interface on the robot's network (the container shares the host's network). The
SDK isn't part of the image: pip install --user booster_robotics_sdk_python
"""
import argparse
import os
import re
import sys
import time

try:
    import booster_robotics_sdk_python as sdk
except ImportError:         # main() says how to install it
    sdk = None

# The robot's DDS profile, which the SDK's own scripts use when it is there. In the container it is
# there only if the robot's /opt/booster is mounted.
DDS_PROFILE = "/opt/booster/config/dds_configs/single-board_configs/fastdds_profile_udp_only.xml"
SERVICE_WAIT_MS = 5000      # for the motion service to show up
START_S = 15.0              # for the wave to show as running (the SDK's T2 wave test waits as long)
FINISH_S = 60.0             # for it to end
POLL_S = 0.2                # between status queries, as in the SDK's test
PAUSE_S = 1.0               # between waves (--repeat)
STOP_HINT = ("A T2 wave ends by itself: to stop the robot at once, put it in damping with the remote "
             "controller (it then can't stand by itself: support it).")


def explain(err):
    """The SDK's error ('API call failed, code = N'), with what N means."""
    meanings = {
        sdk.kRpcStatusCodeTimeout: "no answer in time: the motion service is down, unreachable or busy",
        sdk.kRpcStatusCodeBadRequest: "the robot found the request invalid",
        sdk.kRpcStatusCodeConflict: "it conflicts with what the robot is doing",
        sdk.kRpcStatusCodeRequestTooFrequent: "requests sent too often",
        sdk.kRpcStatusCodeInternalServerError: "the motion service failed",
        sdk.kRpcStatusCodeServerRefused: "the motion service refused it",
        sdk.kRpcStatusCodeStateTransitionFailed: "the robot can't do it from its current state",
    }
    code = re.search(r"code\s*=\s*(-?\d+)", str(err))
    meaning = meanings.get(int(code.group(1))) if code else None
    return f"{err} ({meaning})" if meaning else str(err)


def wave_running(client):
    """True while the robot reports its wave as the whole-body motion running."""
    st = client.GetTrainedTrajStatus()
    return st.status == sdk.TrainedTrajStatus.kRunning and st.traj_id == str(int(sdk.LocoApiId.kWaveHand))


def follow(client, label):
    """Waits for the wave to start, then to end, and says so; exits if either takes too long."""
    asked, started, error = time.monotonic(), None, None
    while True:
        try:
            running, error = wave_running(client), None
        except RuntimeError as e:   # keep asking: the time limits below still apply
            running, error = None, e
        now = time.monotonic()
        if started is None:
            if running:
                started = now
                print(f"{label}: waving ({now - asked:.1f} s after the request)")
            elif now - asked > START_S:
                last = f" (the last status query: {explain(error)})" if error else ""
                sys.exit(f"{label}: the robot accepted the wave, but didn't start it "
                         f"within {START_S:.0f} s{last}.")
        elif running is False:
            print(f"{label}: done, after {now - started:.1f} s")
            return
        elif now - started > FINISH_S:
            sys.exit(f"{label}: still waving after {FINISH_S:.0f} s. {STOP_HINT}")
        time.sleep(POLL_S)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--iface", default=os.environ.get("BOOSTER_NET_IF", "lo"),
                    help="the network interface DDS uses (default: lo, or BOOSTER_NET_IF)")
    ap.add_argument("--robot-name", default=os.environ.get("BOOSTER_ROBOT_NAME", ""),
                    help="for a robot started with a name (default: none, or BOOSTER_ROBOT_NAME)")
    ap.add_argument("--repeat", type=int, default=1, metavar="N",
                    help="wave N times, one after the other (default 1)")
    ap.add_argument("--prepare", action="store_true", help="switch the robot to Prepare mode first")
    ap.add_argument("--yes", action="store_true", help="wave without asking first")
    ap.add_argument("--check", action="store_true",
                    help="connect, report the robot's state and whether it can wave, then exit: "
                         "moves nothing")
    args = ap.parse_args()
    if args.repeat < 1:
        sys.exit("--repeat must be 1 or more")
    if sdk is None:
        sys.exit("booster_robotics_sdk_python isn't installed here (it isn't part of the image): "
                 "pip install --user booster_robotics_sdk_python")
    sys.stdout.reconfigure(line_buffering=True)     # progress shows at once, in a log too

    # Connect: DDS first, then the client of the robot's motion service.
    if not os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE") and os.path.isfile(DDS_PROFILE):
        os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = DDS_PROFILE
    sdk.ChannelFactory.Instance().Init(0, args.iface)
    client = sdk.B1LocoClient()
    if args.robot_name:
        client.InitWithName(args.robot_name)
    else:
        client.Init()
    where = f"on {args.iface!r}" + (f" for the robot {args.robot_name!r}" if args.robot_name else "")
    print(f"Looking for the robot's motion service {where}...")
    if not client.WaitForService(SERVICE_WAIT_MS):
        sys.exit(f"No motion service {where} within {SERVICE_WAIT_MS // 1000} s. On the robot itself, "
                 "use lo; from another computer, or if the service runs on another board, the interface "
                 "on the robot's network (--iface; ip -br addr lists them).")

    # What the robot is doing. Reading moves nothing.
    try:
        info = client.GetRobotInfo()
        status = client.GetStatus()
    except RuntimeError as e:
        sys.exit(f"The robot didn't answer: {explain(e)}")
    try:
        traj, traj_error = client.GetTrainedTrajStatus(), None
    except RuntimeError as e:       # older motion software: it can't say when the wave ends
        traj, traj_error = None, e
    mode = status.current_mode
    print(f"Robot: {info.name or '(no name)'}, model {info.model or '?'}, software {info.version or '?'}")
    print(f"Mode: {mode.name}, body control {status.current_body_control.name}, "
          f"actions: {', '.join(a.name for a in status.current_actions) or 'none'}")
    if traj is None:
        print(f"Whole-body motion: not reported ({explain(traj_error)})")
    elif traj.status == sdk.TrainedTrajStatus.kRunning:
        print(f"Whole-body motion: {traj.traj_id!r} running")
    else:
        print("Whole-body motion: none")

    problems = []
    if "T2" not in info.model.upper():
        problems.append(f"this is a {info.model or 'robot of unknown model'}, and this script waves a T2 "
                        "(on other models the wave doesn't end by itself)")
    if mode not in (sdk.RobotMode.kPrepare, sdk.RobotMode.kWalking, sdk.RobotMode.kSoccer):
        problems.append(f"it is in {mode.name} mode, and must stand under its own control to wave "
                        "(Prepare, Walking or Soccer mode)")
    if traj is not None and traj.status == sdk.TrainedTrajStatus.kRunning:
        problems.append(f"it is busy with the whole-body motion {traj.traj_id!r}: wait for it to end")
    if traj is None and args.repeat > 1:
        problems.append("it doesn't report when a wave ends, so it can't wave several times "
                        "in a row (--repeat)")
    if problems:
        sys.exit("Can't wave: " + "; ".join(problems) + ".")
    switch = args.prepare and mode != sdk.RobotMode.kPrepare
    plan = ("switch to Prepare mode, then " if switch else "") + (
        f"wave {args.repeat} times" if args.repeat > 1 else "wave")
    if args.check:
        print(f"It can {plan}. Nothing moved (--check).")
        return 0

    if not args.yes:
        if not sys.stdin.isatty():
            sys.exit(f"The robot would {plan}, but there's no terminal to confirm on: "
                     "add --yes, or use docker exec -it.")
        answer = input(f"The robot will {plan}. Is the area around it clear? [y/N] ")
        if answer.strip().lower() not in ("y", "yes"):
            print("Not waving.")
            return 1

    if switch:
        print(f"Switching from {mode.name} to Prepare mode...")
        try:
            client.ChangeMode(sdk.RobotMode.kPrepare)
        except RuntimeError as e:
            sys.exit(f"The robot didn't switch to Prepare mode: {explain(e)}")
        mode = sdk.RobotMode.kPrepare
        time.sleep(1.0)             # let it settle, as the SDK's test does after a mode change

    for n in range(1, args.repeat + 1):
        label = f"Wave {n}/{args.repeat}" if args.repeat > 1 else "Wave"
        print(f"{label}: asking the robot (WaveHand)...")
        try:
            client.WaveHand(sdk.HandAction.kHandOpen)   # kHandOpen starts it; a T2 wave ends by itself
        except RuntimeError as e:
            tip = ("" if mode == sdk.RobotMode.kPrepare
                   else " Try --prepare: the SDK's notes wave the T2 from Prepare mode.")
            sys.exit(f"{label}: the robot refused it: {explain(e)}.{tip}")
        if traj is None:
            print(f"{label}: sent. The robot doesn't report its whole-body motion, so this can't tell "
                  "when the wave ends.")
            return 0
        try:
            follow(client, label)
        except KeyboardInterrupt:
            print(f"\nStopped watching. {STOP_HINT}", file=sys.stderr)
            return 130
        if n < args.repeat:
            time.sleep(PAUSE_S)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print(file=sys.stderr)
        sys.exit(130)
