"""Longitudinal ground constraints, pitch and contact-driven nose-wheel lift."""
from ..algorithms.vehicle import MAIN, OFFSET


def model_xml(gap):
    jaws = tyres = ""
    for name, sign in (("left", 1), ("right", -1)):
        tyres += f'<geom name="{name}" type="sphere" size=".33" pos="{MAIN} {sign*.425} 0"/>'
        jaws += f"""
        <body name="{name}_jaw" pos="0 {sign*.98} 0">
          <joint name="{name}" type="slide" axis="0 {-sign} 0" damping="6000"/>
          <geom type="box" pos="-.35 0 .105" size=".05 .115 .06" mass="40"/>
          <geom type="box" pos=".35 0 .105" size=".05 .115 .06" mass="40"/>
        </body>"""
    return f"""<mujoco model="straight pushback">
    <option timestep=".002" integrator="implicitfast" gravity="0 0 -9.81"/>
    <default>
      <geom condim="1" solref=".006 1" solimp=".99 .999 .001"/>
    </default>
    <worldbody>
      <geom name="ground" type="plane" size="60 10 .1"/>
      <body name="aircraft" pos="{-MAIN} 0 .33">
        <joint name="main" type="slide" axis="1 0 0" damping="1500"/>
        <joint name="pitch" type="hinge" axis="0 1 0"/>
        <inertial pos="1.36 0 2" mass="50000" diaginertia="1500000 3000000 3500000"/>
        <geom type="capsule" fromto="-17 0 3 15 0 3" size="1.8" contype="0" conaffinity="0"/>
        {tyres}
      </body>
      <body name="tug" pos="{gap+OFFSET} 0 0">
        <joint name="drive" type="slide" axis="1 0 0"/>
        <geom type="box" pos="1.46 0 .6" size="2.45 1.4 .5" mass="14000"/>
        <body name="deck" pos="{-OFFSET} 0 0">
          <joint name="lift" type="slide" axis="0 0 1" damping="80000"/>
          <inertial pos="0 0 0" mass="400" diaginertia="100 100 100"/>
          {jaws}
        </body>
      </body>
    </worldbody>
    </mujoco>"""
