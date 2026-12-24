"""Contact-only SCARA workcell. Lengths in metres and time in seconds.

The controller receives estimated XY coordinates. The free parcel is initialized
once and moved solely by MuJoCo dynamics. No grasp weld or payload teleport.
"""

from dataclasses import dataclass

import mujoco as mj
import numpy as np

from .core import inverse

MODEL = """
<mujoco model="sorting_cell">
  <option timestep=".002" integrator="implicitfast" cone="elliptic"
          impratio="20" solver="Newton" tolerance="1e-9"/>
  <default>
    <geom condim="4" friction="1.2 .003 .0002" solref=".006 1" solimp=".97 .995 .001"/>
    <joint armature=".002"/>
    <default class="link">
      <geom type="capsule" size=".014" density="900" rgba=".05 .35 .5 1"/>
    </default>
    <default class="finger">
      <joint type="slide" armature=".003" damping="1" range="0 .021"/>
      <geom type="box" size=".004 .013 .013" mass=".028" friction="1.5 .005 .0005" rgba="1 .6 .08 1"/>
    </default>
  </default>
  <worldbody>
    <light pos=".2 .1 .7"/>
    <geom name="table" type="plane" size=".6 .6 .04" rgba=".87 .89 .9 1"/>
    <geom name="divider" type="box" pos=".24 0 .025" size=".20 .008 .025" rgba=".45 .53 .6 1"/>
    <body name="parcel" pos=".2 -.1 .015">
      <freejoint/>
      <geom name="box" type="box" size=".016 .016 .015" mass=".045" rgba=".72 .25 .12 1"/>
    </body>
    <body name="upper" pos="0 0 .22">
      <joint name="q1" type="hinge" axis="0 0 1" armature=".022"/>
      <geom name="link1" class="link" fromto="0 0 0 .24 0 0"/>
      <body name="forearm" pos=".24 0 0">
        <joint name="q2" type="hinge" axis="0 0 1" armature=".012"/>
        <geom name="link2" class="link" fromto="0 0 0 .20 0 0"/>
        <body name="wrist" pos=".2 0 0">
          <joint name="yaw" type="hinge" axis="0 0 1" armature=".004"/>
          <joint name="lift" type="slide" axis="0 0 1" range="-.212 -.065" armature=".02"/>
          <geom name="palm" type="box" pos="0 0 .032" size=".041 .018 .012" mass=".080"/>
          <site name="tcp" size=".003"/>
          <body name="left" pos="-.033 0 0">
            <joint name="jaw1" class="finger" axis="1 0 0"/>
            <geom name="pad1" class="finger"/>
          </body>
          <body name="right" pos=".033 0 0">
            <joint name="jaw2" class="finger" axis="-1 0 0"/>
            <geom name="pad2" class="finger"/>
          </body>
        </body>
      </body>
    </body>
  </worldbody>
  <actuator>
    <position joint="q1" kp="360" kv="9"/>
    <position joint="q2" kp="220" kv="4.5"/>
    <position joint="yaw" kp="50" kv=".92"/>
    <position joint="lift" kp="3000" kv="42"/>
    <position joint="jaw1" kp="1100" kv="8"/>
    <position joint="jaw2" kp="1100" kv="8"/>
  </actuator>
</mujoco>
"""

HOME = (0.225, -0.14)
PICK_Z = 0.017
TRAVEL_Z = 0.112
TOLERANCE = 0.002


@dataclass
class Motion:
    status: str
    final_xy: tuple
    peak_z: float
    elapsed: float
    contact_steps: int
    forbidden_contacts: int
    trace: list


def joints(xy):
    pose = inverse(*xy)
    if pose is None:
        raise ValueError("unreachable")
    a, b = pose
    return a, b, -a - b


class Cell:
    def __init__(self, xml=MODEL):
        self.model = mj.MjModel.from_xml_string(xml)
        self.box, self.floor, self.bar = [
            self.model.geom(n).id for n in ("box", "table", "divider")
        ]
        self.pads = {self.model.geom(n).id for n in ("pad1", "pad2")}
        self.dt = self.model.opt.timestep

    def transfer(self, actual, pick, drop, *, fault=None, record=False, stabilize=False,
                 adaptive=False):
        """Only the simulator gets actual. Arm targets depend solely on pick and drop."""
        d = mj.MjData(self.model)
        d.qpos[:2] = actual
        d.qpos[7:] = (*joints(HOME), TRAVEL_Z - 0.22, 0.0, 0.0)
        d.ctrl[:] = d.qpos[7:]
        mj.mj_forward(self.model, d)
        peak_z = float(d.qpos[2])
        contacts = forbidden = 0
        trace = []
        failure = None

        def phase(name, xy, z, close, seconds, hold=0.09):
            nonlocal peak_z, contacts, forbidden, failure
            start = d.ctrl.copy()
            jaw = 0.018 if close else 0.0
            target = np.array((*joints(xy), z - 0.22, jaw, jaw))
            steps = round(seconds / self.dt)
            bilateral = 0
            settled = 0
            for step in range(1, steps + round(hold / self.dt) + 1):
                f = min(step / steps, 1.0)
                blend = f * f * (3 - 2 * f)
                if stabilize and name == "carry":
                    blend = f**3 * (10 - 15 * f + 6 * f * f)
                d.ctrl[:] = start + (target - start) * blend
                if stabilize:
                    # Cancel measured shoulder + elbow yaw. The position servo
                    # has torque kp*(ref-q) - kv*qdot. Add velocity feedforward
                    # to track a moving reference without its damping lag.
                    d.ctrl[2] = -(d.qpos[7] + d.qpos[8]) - (0.92 / 50) * (d.qvel[6] + d.qvel[7])
                if fault == "grip_loss" and name == "carry" and step >= steps // 5:
                    d.ctrl[4:] = 0
                mj.mj_step(self.model, d)
                peak_z = max(peak_z, float(d.qpos[2]))
                touching = set()
                for k in range(d.ncon):
                    c = d.contact[k]
                    a, b = int(c.geom1), int(c.geom2)
                    if self.box in (a, b):
                        other = b if a == self.box else a
                        if other in self.pads:
                            touching.add(other)
                        elif other != self.floor:
                            forbidden += 1
                    else:
                        forbidden += 1
                if len(touching) == 2:
                    contacts += 1
                    bilateral += 1
                if record and step % 10 == 0:
                    trace.append(
                        [
                            name,
                            round(d.time, 4),
                            *np.round(d.qpos[:3], 6).tolist(),
                            *np.round(d.site("tcp").xpos, 6).tolist(),
                            len(touching),
                        ]
                    )
                if forbidden:
                    failure = "unexpected_contact"
                    return False
                # This monitor uses finger contact, never the simulator's true XY.
                if name in ("lift", "carry", "lower") and len(touching) < 2:
                    failure = "grip_lost"
                    return False
                # Only use arm and finger encoders and the two contact switches.
                # End the dwell early after 16 ms of stillness. A closed jaw
                # rests against the object, so do not demand zero jaw error.
                if adaptive and step >= steps:
                    still = (
                        max(abs(d.qvel[6:9])) < 0.025
                        and max(abs(d.qvel[9:])) < 0.003
                        and max(abs(d.qpos[7:9] - target[:2])) < 0.0009
                        and abs(d.qpos[10] - target[3]) < 0.0016
                        and (len(touching) == 2 if close else not touching)
                    )
                    settled = settled + 1 if still else 0
                    if settled >= 8 and (name != "close" or bilateral >= round(0.05 / self.dt)):
                        break
            if name == "close" and bilateral < round(0.05 / self.dt):
                failure = "no_grip"
                return False
            return True

        # Peak slope of the normalized quintic is 1.875. Lengthen the
        # carry phase for large joint excursions, keeping the reference
        # rate below 1.65 rad/s before the optional 10% shortening.
        travel = max(abs(a - b) for a, b in zip(joints(pick), joints(drop)))
        carry_time = max(1.06, np.ceil(1.875 * travel / (1.65 * self.dt)) * self.dt)
        stages = [
            ("approach", pick, TRAVEL_Z, False, 0.44),
            ("descend", pick, PICK_Z, False, 0.35),
            ("close", pick, PICK_Z, True, 0.12),
            ("lift", pick, TRAVEL_Z, True, 0.38),
            ("carry", drop, TRAVEL_Z, True, carry_time if stabilize else 0.72),
            ("lower", drop, PICK_Z + 0.0007, True, 0.38),
            ("release", drop, PICK_Z + 0.0007, False, 0.12),
            ("retreat", drop, TRAVEL_Z, False, 0.34),
        ]
        for name, xy, z, close, seconds in stages:
            if adaptive:
                # Shorten unloaded strokes. Vary transport speed only if both
                # fingers have stopped sliding and measured arm motion is low.
                if name in ("approach", "descend", "retreat"):
                    seconds *= 0.85
                elif name == "carry" and max(abs(d.qvel[6:])) < 0.003:
                    seconds *= 0.90
            if not phase(name, xy, z, close, seconds):
                break
        # Let a dropped parcel come to rest with no additional arm commands.
        if failure:
            mj.mj_step(self.model, d, nstep=200)
        if record:
            trace.append(
                [
                    "stop",
                    round(d.time, 4),
                    *np.round(d.qpos[:3], 6).tolist(),
                    *np.round(d.site("tcp").xpos, 6).tolist(),
                    0,
                ]
            )
        return Motion(
            failure or "complete",
            tuple(float(v) for v in d.qpos[:2]),
            peak_z,
            round(d.time, 4),
            contacts,
            forbidden,
            trace,
        )
