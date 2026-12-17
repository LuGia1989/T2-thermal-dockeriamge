#!/usr/bin/env python3
"""Booster T2 whole-body dance: LocoApiId.kWholeBodyDance, from booster_robotics_sdk_python.

Sends the robot's motion service a kWholeBodyDance request (2029: what B1LocoClient.WholeBodyDance
sends) for one of its built-in dances, then follows the dance until the robot reports it done. While a
dance runs, GetTrainedTrajStatus() reports it under the dance's own number, its WholeBodyDanceId, and not
under 2029 the way a T2 wave runs under 2005: "0" for the Arabic dance, "12" for the street dance.

First it reads the robot's model, mode and status: it dances only a T2 that stands under its own control
(Prepare, Walking or Soccer mode) and isn't busy with another whole-body motion. Then it asks you to
confirm (--yes doesn't). Whole-body dances run in Prepare mode: from Walking or Soccer mode it switches
the robot to Prepare first, as the SDK's notes advise.

Safety: the dances, and the two kicks among them, swing the arms and legs: keep a wide area around the
robot clear and the remote controller at hand. A dance ends by itself. There's no request to stop one,
and Prepare mode (the remote controller's stand) doesn't stop it: to stop the robot at once, put it in
damping with the remote controller (it then can't stand by itself: support it).

In the container, on the robot:
    python3 /workspace/actions/wholebodydance.py --list             # the dances: connects to nothing
    python3 /workspace/actions/wholebodydance.py --check            # connect, report: moves nothing
    python3 /workspace/actions/wholebodydance.py                    # the Arabic dance, after you confirm
    python3 /workspace/actions/wholebodydance.py street --repeat 2  # the street dance, twice
From the host: docker exec -it ros2-thermal-allfiles python3 /workspace/actions/wholebodydance.py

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
ANSWER_MS = 5000            # for the robot to answer a dance request (the SDK's async example allows 3 s)
SETTLE_S = 2.0              # to settle in Prepare mode (the SDK's test waits 1 to 2 s after a mode change)
START_S = 15.0              # for the dance to show as running (the SDK's dance test waits as long)
FINISH_S = 300.0            # for it to end (twice what the SDK's async dance example allows)
POLL_S = 0.2                # between status queries, as in the SDK's test
PAUSE_S = 2.0               # between dances (--repeat)
STOP_HINT = ("A dance ends by itself. There's no request to stop one, and Prepare mode (the remote "
             "controller's stand) doesn't stop it: to stop the robot at once, put it in damping with the "
             "remote controller (it then can't stand by itself: support it).")

# The dances (WholeBodyDanceId): what each is, and the names this script takes for it. --list shows the
# first name; the others are the ones the SDK's CLI takes (python_example.sdk_pybind_b1_example: wbd NAME).
# A dance's number, or its WholeBodyDanceId name (kStreetDance), works too.
DANCES = {
    "kArbicDance": ("Arabic dance", ("arabic", "arbic")),
    "kMichaelDance1": ("Michael dance 1", ("michael1", "m1")),
    "kMichaelDance2": ("Michael dance 2", ("michael2", "m2")),
    "kMichaelDance3": ("Michael dance 3", ("michael3", "m3")),
    "kBoxingStyleKick": ("Boxing-style kick", ("boxkick", "bk")),
    "kRoundhouseKick": ("Roundhouse kick", ("roundkick", "rk")),
    "kShanHeGuRenDance": ("Shan He Gu Ren dance", ("shanhe", "shanheguren")),
    "kGaiGeChunFengDance": ("Gai Ge Chun Feng dance", ("gaige", "gaigechunfeng")),
    "kMichaelDance1And2": ("Michael dances 1 and 2", ("michael12", "m12", "michael1and2")),
    "kBowAndArrow": ("Bow and arrow", ("bow", "bowarrow", "bowandarrow")),
    "kCharlestonDance": ("Charleston dance", ("charleston", "charleston-dance")),
    "kStreetDance": ("Street dance", ("street", "street-dance", "流行街舞", "eeniemeenie", "eenie-meenie")),
    "kSweetSwayDance": ("Sweet sway dance",
                        ("sweetsway", "sweet-sway", "心动摇摆", "jidong", "jidongsuixin", "悸动随心舞")),
}


def title(dance):
    """What a dance (a WholeBodyDanceId) is, for people."""
    return DANCES.get(dance.name, (dance.name,))[0]


def find_dance(name):
    """The WholeBodyDanceId a name, a number or a WholeBodyDanceId name stands for; None if none."""
    key = name.strip().lower()
    for member, dance in sdk.WholeBodyDanceId.__members__.items():
        names = DANCES[member][1] if member in DANCES else ()
        if key in names or key in (str(int(dance)), member.lower(), member[1:].lower()):
            return dance
    return None


def dance_list():
    """The dances this SDK knows, one a line: number, name, what it is."""
    lines = []
    for member, dance in sdk.WholeBodyDanceId.__members__.items():
        name = DANCES[member][1][0] if member in DANCES else member
        lines.append(f"  {int(dance):>2}  {name:<11} {title(dance)} ({member})")
    return "\n".join(lines)


def motion(traj_id):
    """A whole-body motion's traj_id (from GetTrainedTrajStatus), with what it is when the SDK names it."""
    for dance in sdk.WholeBodyDanceId.__members__.values():
        if traj_id == str(int(dance)):
            return f"{traj_id!r} ({title(dance)})"
    for name, api in sdk.LocoApiId.__members__.items():
        if traj_id == str(int(api)):
            return f"{traj_id!r} ({name})"
    return repr(traj_id)


def explain(err):
    """An SDK error ('API call failed, code = N'), or a status code N, with what N means."""
    meanings = {
        sdk.kRpcStatusCodeTimeout: "no answer in time: the motion service is down, unreachable or busy",
        sdk.kRpcStatusCodeBadRequest: "the robot found the request invalid",
        sdk.kRpcStatusCodeConflict: "it conflicts with what the robot is doing",
        sdk.kRpcStatusCodeRequestTooFrequent: "requests sent too often",
        sdk.kRpcStatusCodeInternalServerError: "the motion service failed",
        sdk.kRpcStatusCodeServerRefused: "the motion service refused it",
        sdk.kRpcStatusCodeStateTransitionFailed: "the robot can't do it from its current state",
        sdk.kRpcStatusCodeInvalid: "no valid status",
    }
    if isinstance(err, int):
        code, text = err, f"code = {err}"
    else:
        found = re.search(r"code\s*=\s*(-?\d+)", str(err))
        code, text = (int(found.group(1)) if found else None), str(err)
    meaning = meanings.get(code)
    return f"{text} ({meaning})" if meaning else text


def running(client):
    """The traj_id of the whole-body motion running now ('' if the robot doesn't say which), or None."""
    st = client.GetTrainedTrajStatus()
    return st.traj_id if st.status == sdk.TrainedTrajStatus.kRunning else None


def follow(client, dance, label, answered):
    """Waits for the dance to start, then to end, and says so; exits if either takes too long."""
    mine = str(int(dance))      # its traj_id while it runs: the dance's number, not 2029
    asked, started = time.monotonic(), None
    while True:
        try:
            seen = running(client)
        except RuntimeError as e:   # keep asking: the time limits below still apply
            seen = e
        now = time.monotonic()
        if started is None:
            if seen == mine:
                started = now
                print(f"{label}: dancing ({now - asked:.1f} s after the request)")
            elif now - asked > START_S:
                how = "accepted the dance, but" if answered else "didn't answer the request, and"
                if isinstance(seen, RuntimeError):
                    why = f" (the last status query: {explain(seen)})."
                elif seen is not None:
                    why = f": it runs the whole-body motion {motion(seen)} instead. {STOP_HINT}"
                else:
                    why = "."
                sys.exit(f"{label}: the robot {how} didn't start it within {START_S:.0f} s{why}")
        elif not isinstance(seen, RuntimeError) and seen != mine:
            print(f"{label}: done, after {now - started:.1f} s")
            return
        elif now - started > FINISH_S:
            sys.exit(f"{label}: still dancing after {FINISH_S:.0f} s. {STOP_HINT}")
        time.sleep(POLL_S)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dance", nargs="?", default="arabic",
                    help="the dance: a name, a number or a WholeBodyDanceId name (default: arabic; "
                         "--list lists them)")
    ap.add_argument("--list", action="store_true", help="list the dances, then exit: connects to nothing")
    ap.add_argument("--iface", default=os.environ.get("BOOSTER_NET_IF", "lo"),
                    help="the network interface DDS uses (default: lo, or BOOSTER_NET_IF)")
    ap.add_argument("--robot-name", default=os.environ.get("BOOSTER_ROBOT_NAME", ""),
                    help="for a robot started with a name (default: none, or BOOSTER_ROBOT_NAME)")
    ap.add_argument("--repeat", type=int, default=1, metavar="N",
                    help="dance N times, one after the other (default 1)")
    ap.add_argument("--yes", action="store_true", help="dance without asking first")
    ap.add_argument("--check", action="store_true",
                    help="connect, report the robot's state and whether it can dance, then exit: "
                         "moves nothing")
    args = ap.parse_args()
    if args.repeat < 1:
        sys.exit("--repeat must be 1 or more")
    if sdk is None:
        sys.exit("booster_robotics_sdk_python isn't installed here (it isn't part of the image): "
                 "pip install --user booster_robotics_sdk_python")
    if args.list:
        print(f"Whole-body dances (WholeBodyDanceId): number, name, what it is\n{dance_list()}")
        return 0
    dance = find_dance(args.dance)
    if dance is None:
        sys.exit(f"No dance {args.dance!r}. The dances:\n{dance_list()}")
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
    except RuntimeError as e:       # older motion software: it can't say when a dance ends
        traj, traj_error = None, e
    mode = status.current_mode
    print(f"Robot: {info.name or '(no name)'}, model {info.model or '?'}, software {info.version or '?'}")
    print(f"Mode: {mode.name}, body control {status.current_body_control.name}, "
          f"actions: {', '.join(a.name for a in status.current_actions) or 'none'}")
    if traj is None:
        print(f"Whole-body motion: not reported ({explain(traj_error)})")
    elif traj.status == sdk.TrainedTrajStatus.kRunning:
        print(f"Whole-body motion: {motion(traj.traj_id)} running")
    else:
        print("Whole-body motion: none")

    problems = []
    if "T2" not in info.model.upper():
        problems.append(f"this is a {info.model or 'robot of unknown model'}, and this script is for a T2")
    if mode not in (sdk.RobotMode.kPrepare, sdk.RobotMode.kWalking, sdk.RobotMode.kSoccer):
        problems.append(f"it is in {mode.name} mode, and must stand under its own control to dance "
                        "(Prepare, Walking or Soccer mode)")
    if traj is not None and traj.status == sdk.TrainedTrajStatus.kRunning:
        problems.append(f"it is busy with the whole-body motion {motion(traj.traj_id)}: wait for it to end")
    if traj is None and args.repeat > 1:
        problems.append("it doesn't report when a dance ends, so it can't dance several times "
                        "in a row (--repeat)")
    if problems:
        sys.exit("Can't dance: " + "; ".join(problems) + ".")
    switch = mode != sdk.RobotMode.kPrepare
    plan = (f"switch from {mode.name} to Prepare mode, then " if switch else "") + (
        f'perform "{title(dance)}"' + (f" {args.repeat} times" if args.repeat > 1 else ""))
    if args.check:
        print(f"It can {plan}. Nothing moved (--check).")
        return 0

    if not args.yes:
        if not sys.stdin.isatty():
            sys.exit(f"The robot would {plan}, but there's no terminal to confirm on: "
                     "add --yes, or use docker exec -it.")
        answer = input(f"The robot will {plan}. Is the area around it clear, and the remote controller "
                       "at hand? [y/N] ")
        if answer.strip().lower() not in ("y", "yes"):
            print("Not dancing.")
            return 1

    if switch:
        print(f"Switching from {mode.name} to Prepare mode, where whole-body dances run...")
        try:
            client.ChangeMode(sdk.RobotMode.kPrepare)
        except RuntimeError as e:
            sys.exit(f"The robot didn't switch to Prepare mode: {explain(e)}")
        time.sleep(SETTLE_S)

    body = sdk.WholeBodyDanceParameter(dance).to_json_str()      # {"dance_id":N}
    for n in range(1, args.repeat + 1):
        label = f"Dance {n}/{args.repeat}" if args.repeat > 1 else "Dance"
        print(f"{label}: asking the robot (LocoApiId.kWholeBodyDance, {body})...")
        code = client.SendApiRequest(sdk.LocoApiId.kWholeBodyDance, body, ANSWER_MS)
        answered = code == sdk.kRpcStatusCodeSuccess
        if not answered and (code != sdk.kRpcStatusCodeTimeout or traj is None):
            sys.exit(f"{label}: the robot didn't accept it: {explain(code)}.")
        if traj is None:
            print(f"{label}: accepted. The robot doesn't report its whole-body motion, so this can't tell "
                  "when the dance ends.")
            return 0
        if not answered:    # the request may still have reached it: see whether the dance starts
            print(f"{label}: no answer within {ANSWER_MS // 1000} s; watching whether it starts anyway...")
        try:
            follow(client, dance, label, answered)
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
