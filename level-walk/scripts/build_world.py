#!/usr/bin/env python3
"""Generate the 2026lle wearable model and level track from the upstream xacro and meshes."""

import argparse
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np


NS = "{http://www.ros.org/wiki/xacro}"
SKIN = (.82, .51, .33)
HAIR = (.10, .066, .052)
SHIRT = (.73, .29, .12)
TROUSERS = (.16, .22, .27)
SHOES = (.23, .25, .27)
SOLE = (.63, .66, .65)
STRAP = (.10, .15, .18)
FRAME = (.07, .35, .68)
METAL = (.07, .42, .78)
HUMAN_MASS = 65.0
SHOE_SIZE = (.097, .250, .022)
SHOE_Y = .065
SOLE_BOTTOM = -.102


def numbers(values):
    return " ".join(f"{v:.10g}" for v in values)


def node(parent, tag, value=None, **attributes):
    element = ET.SubElement(parent, tag, attributes)
    if value is not None:
        element.text = str(value)
    return element


def pose(parent, xyz, rpy=(0, 0, 0), **kwargs):
    return node(parent, "pose", numbers((*xyz, *rpy)), **kwargs)


def vector(text):
    return np.array([float(s) for s in text.split()])


def rotation(rpy):
    r, p, y = rpy
    cr, cp, cy = map(math.cos, (r, p, y))
    sr, sp, sy = map(math.sin, (r, p, y))
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def mesh_bounds(mesh_path, xyz, rpy):
    """Get a link-local AABB after applying the exact upstream visual transform."""
    raw = mesh_path.read_bytes()
    count, = struct.unpack_from("<I", raw, 80)
    if len(raw) != 84+50*count:
        raise ValueError(f"Expected upstream binary STL: {mesh_path}")
    triangle = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    verts = np.frombuffer(raw, dtype=triangle, count=count, offset=84)["v"].reshape(-1, 3)
    placed = verts @ rotation(rpy).T + xyz
    return placed.min(axis=0), placed.max(axis=0)


def geometry(parent, kind, dimensions):
    shape = node(node(parent, "geometry"), kind)
    if kind == "mesh":
        node(shape, "uri", dimensions)
    elif kind == "box":
        node(shape, "size", numbers(dimensions))
    elif kind == "ellipsoid":
        node(shape, "radii", numbers(dimensions))
    elif kind == "cylinder":
        node(shape, "radius", dimensions[0])
        node(shape, "length", dimensions[1])
    elif kind == "sphere":
        node(shape, "radius", dimensions[0])
    elif kind == "plane":
        node(shape, "normal", "0 0 1")
        node(shape, "size", numbers(dimensions))
    else:
        raise ValueError(kind)


def visual(link, name, kind, dimensions, position, color, angles=(0, 0, 0)):
    item = node(link, "visual", name=name)
    pose(item, position, angles)
    geometry(item, kind, dimensions)
    material = node(item, "material")
    node(material, "ambient", numbers((*color, 1)))
    node(material, "diffuse", numbers((*color, 1)))
    node(material, "specular", ".05 .05 .05 1")
    return item


def friction(collision, mu):
    ode = node(node(node(collision, "surface"), "friction"), "ode")
    node(ode, "mu", mu)
    node(ode, "mu2", mu)


def ellipsoid(link, parts, name, position, radii, color, mass_fraction=0, angles=(0, 0, 0)):
    visual(link, name, "ellipsoid", radii, position, color, angles)
    # The shoe box remains the sole contact on each foot for the two audit sensors.
    # Use simple convex primitives for the other body segments in case of a fall.
    if not link.get("name").endswith("_foot") and (mass_fraction or name=="knee_cloth"):
        collision = node(link, "collision", name=name+"_contact")
        pose(collision,position,angles)
        if name=="knee_cloth":
            geometry(collision,"sphere",(min(radii),))
        elif name.startswith(("forearm_", "sleeve_", "trousers_")):
            geometry(collision,"cylinder",(min(radii[:2])*.90,1.80*radii[2]))
        else:
            # Approximate the pelvis, torso, hands and head inside the visual envelope.
            geometry(collision,"box",1.78*np.array(radii))
        friction(collision,.5)
    if mass_fraction:
        mass = HUMAN_MASS*mass_fraction
        a, b, c = np.asarray(radii)**2
        axes = rotation(angles)
        inertia = axes @ (mass/5*np.diag((b+c, a+c, a+b))) @ axes.T
        parts.append((mass, np.asarray(position), inertia))


def limb(link, parts, name, start, end, width, depth, color, mass_fraction=0):
    start, end = np.asarray(start), np.asarray(end)
    delta = end-start
    length = np.linalg.norm(delta)
    # Orient local +Z towards the second endpoint; the visual is symmetric about its centre.
    angles = (0, math.atan2(np.linalg.norm(delta[:2]), delta[2]), math.atan2(delta[1], delta[0]))
    ellipsoid(link, parts, name, (start+end)/2, (width, depth, length/2+.015),
              color, mass_fraction, angles)


def write_inertia(link, parts):
    total = sum(p[0] for p in parts)
    com = sum(m*c for m, c, _ in parts)/total
    matrix = np.zeros((3, 3))
    for mass, centre, inertia in parts:
        d = centre-com
        matrix += inertia + mass*(np.dot(d, d)*np.eye(3)-np.outer(d, d))
    if np.linalg.eigvalsh(matrix)[0] <= 0:
        raise ValueError(f"Nonpositive inertia on {link.get('name')}")
    inertial = node(link, "inertial")
    pose(inertial, com)
    node(inertial, "mass", f"{total:.12g}")
    tensor = node(inertial, "inertia")
    for field, (i, j) in zip(("ixx","ixy","ixz","iyy","iyz","izz"),
                             ((0,0),(0,1),(0,2),(1,1),(1,2),(2,2))):
        node(tensor, field, f"{matrix[i,j]:.12g}")
    return total


def upper_body(link, parts, hip_z):
    # Head and trunk remain rigidly attached to the pelvis.
    def body(name, at, radii, color, fraction=0):
        ellipsoid(link, parts, name, (at[0], at[1], at[2]+hip_z), radii, color, fraction)

    body("trouser_pelvis", (0,.018,.032), (.176,.106,.120), TROUSERS,.115)
    body("shirt_waist", (0,.026,.184), (.147,.108,.174), SHIRT,.141)
    body("shirt_chest", (0,.028,.347), (.192,.122,.199), SHIRT,.19)
    body("collar", (0,.025,.493), (.083,.077,.038), (.51,.17,.08))
    body("neck", (0,.028,.527), (.050,.052,.061), SKIN,.012)
    body("head", (0,.038,.669), (.086,.100,.125), SKIN,.069)
    body("hair", (0,.024,.727), (.087,.098,.076), HAIR)
    body("nose", (0,.133,.662), (.016,.020,.022), SKIN)
    for side, sign in (("r",1),("l",-1)):
        body(f"eye_{side}", (sign*.033,.128,.684), (.008,.006,.005), HAIR)
        body(f"ear_{side}", (sign*.085,.025,.658), (.013,.021,.026), SKIN)


def revolute(model, name, parent, child, axis_xyz, lower, upper, effort, velocity, damping):
    joint = node(model,"joint",name=name,type="revolute")
    pose(joint,(0,0,0),relative_to=child)
    node(joint,"parent",parent)
    node(joint,"child",child)
    axis = node(joint,"axis")
    node(axis,"xyz",axis_xyz)
    limit = node(axis,"limit")
    for field, value in (("lower",lower),("upper",upper),("effort",effort),("velocity",velocity)):
        node(limit,field,value)
    node(node(axis,"dynamics"),"damping",damping)


def arm(model, side, sign, hip_z):
    name = "shoulder_"+side
    link = node(model,"link",name=name)
    pose(link,(sign*.169,.014,hip_z+.431),relative_to="base_link")
    # Transform the original slightly flexed pose into the shoulder frame. The
    # forearm and hand share the upper arm's link; only the shoulder can swing.
    elbow = (sign*.069,-.055,-.256)
    wrist = (sign*.091,.032,-.457)
    parts = []
    limb(link,parts,"sleeve_"+side,(0,0,0),elbow,.055,.061,SHIRT,.037)
    limb(link,parts,"forearm_"+side,elbow,wrist,.040,.044,SKIN,.029)
    ellipsoid(link,parts,"hand_"+side,(sign*.091,.044,-.491),(.033,.032,.066),SKIN,.0095)
    revolute(model,"j_shoulder_"+side,"base_link",name,"1 0 0",-.65,.65,25,4,.35)
    return write_inertia(link,parts)


def lower_body(links, parts, joints, side, foot_x, mu):
    suffix = side[0]
    sign = 1 if side == "right" else -1
    thigh, shin, foot = [side+"_"+s for s in ("femur","leg","foot")]
    hip = vector(joints["j_hip_"+suffix].get("xyz"))
    knee = vector(joints["j_knee_"+suffix].get("xyz"))
    ankle = vector(joints["j_foot_"+suffix].get("xyz"))
    hip_c = np.array([sign*.135-hip[0], .016, .000])
    knee_c = np.array([sign*(.170 if side=="right" else .141)-hip[0]-knee[0], .006, .000])
    ankle_c = np.array([foot_x,.010, .000])
    for linkname, a, b, w, d, fraction in [
            (thigh, hip_c, knee+knee_c, .071,.077,.101),
            (shin, knee_c, ankle+ankle_c, .053,.059,.0465)]:
        link = links[linkname]
        limb(link, parts[linkname], "trousers_"+linkname, a, b, w, d, TROUSERS, fraction)
        # Cuffs wrap the leg and reach laterally towards the original side uprights.
        c = .57*a+.43*b
        visual(link,"brace_cuff_"+linkname,"cylinder",(w+.004,.044),c,STRAP)
        local_bar_x = -.02 if (side=="right" and linkname==thigh) else (
            -.045 if side=="right" else (.065 if linkname==thigh else 0))
        visual(link,"cuff_mount_"+linkname,"box",(abs(local_bar_x-c[0])+.025,.050,.025),
               ((local_bar_x+c[0])/2,c[1],c[2]),FRAME)
    ellipsoid(links[shin],parts[shin],"knee_cloth",knee_c,(.053,.054,.050),TROUSERS)
    shoe_centre = (foot_x, SHOE_Y, SOLE_BOTTOM+SHOE_SIZE[2]/2)
    visual(links[foot],"outsole","box",SHOE_SIZE,shoe_centre,SOLE)
    ellipsoid(links[foot],parts[foot],"shoe_upper",(foot_x,SHOE_Y,-.055),
              (.048,.125,.039), SHOES,.0135)
    for i, y in enumerate((.057,.078,.098)):
        visual(links[foot],f"lace_{i}","box",(.062,.006,.003),(foot_x,y,-.022),SOLE)
    collision = node(links[foot],"collision",name="sole_"+suffix)
    pose(collision,shoe_centre)
    geometry(collision,"box",SHOE_SIZE)
    friction(collision,mu)
    sensor = node(links[foot],"sensor",name=side+"_sole_sensor",type="contact")
    node(sensor,"always_on","true")
    node(sensor,"update_rate","0")
    node(sensor,"topic","/level_walk/"+side+"/shoe_contacts")
    node(node(sensor,"contact"),"collision","sole_"+suffix)


def track(world, mu):
    ground = node(world,"model",name="ground_plane")
    node(ground,"static","true")
    floor = node(ground,"link",name="link")
    col = node(floor,"collision",name="ground_collision")
    geometry(col,"plane",(2000,2000))
    friction(col,mu)
    visual(floor,"floor","plane",(2000,2000),(0,0,0),(.72,.75,.77))
    # All lane paint is visual only. Distance ticks never create bumps.
    visual(floor,"lane","box",(1.4,48,.001),(0,17,.0006),(.44,.50,.53))
    for sign in (-1,1):
        visual(floor,"edge_"+str(sign),"box",(.018,48,.001),(sign*.67,17,.0017),(.89,.88,.81))
    for i in range(-12,81):
        major = i%2 == 0
        for sign in (-1,1):
            width = .140 if major else .065
            visual(floor,f"tick_{sign}_{i}","box",(width,.016,.001),
                   (sign*(.67-width/2),i*.5,.0020),(.95,.79,.40))


def create_world(source):
    root = ET.parse(source/"urdf/lle.urdf.xacro").getroot()
    meshes = root.findall(NS+"mesh_link")
    joints = {a.get("name"):a for a in root.findall(NS+"sagittal_joint")}
    arguments = {a.get("name"):a.get("default") for a in root.findall(NS+"arg")}
    properties = {}
    for p in root.findall(NS+"property"):
        value = p.get("value")
        if value.startswith("$(arg ") and value.endswith(")"):
            properties[p.get("name")] = arguments[value[6:-1]]
    joint_template = next(m for m in root.findall(NS+"macro") if m.get("name")=="sagittal_joint")
    axis_xyz = joint_template.find("joint/axis").get("xyz")
    contact_template = next(m for m in root.findall(NS+"macro") if m.get("name")=="gz_link")
    mu = float(contact_template.findtext("gazebo/mu1"))

    sdf = ET.Element("sdf",version="1.9")
    world = node(sdf,"world",name="level_walk")
    physics = node(world,"physics",name="level_physics",type="ignored")
    node(physics,"max_step_size","0.001")
    node(physics,"real_time_factor","1")
    node(world,"gravity","0 0 -9.81")
    for file, klass in (("physics","Physics"),("user-commands","UserCommands"),
                        ("scene-broadcaster","SceneBroadcaster"),("contact","Contact")):
        node(world,"plugin",filename="ignition-gazebo-"+file+"-system",
             name="ignition::gazebo::systems::"+klass)
    scene = node(world,"scene")
    node(scene,"ambient",".65 .65 .65 1")
    node(scene,"background",".80 .85 .91 1")
    light = node(world,"light",name="sun",type="directional")
    pose(light,(0,0,8))
    node(light,"cast_shadows","true")
    node(light,"diffuse",".94 .94 .94 1")
    node(light,"specular",".18 .18 .18 1")
    node(light,"direction","-.5 .24 -.88")
    track(world,mu)
    model = node(world,"model",name="wearer_exo",canonical_link="base_link")
    pose(model,(0,0,.033))
    node(model,"self_collide","false")
    links, parts, bounds = {}, {}, {}
    for m in meshes:
        name = m.get("name")
        link = links[name] = node(model,"link",name=name)
        if name!="base_link":
            j = next(j for j in joints.values() if j.get("child")==name)
            pose(link,vector(j.get("xyz")),vector(j.get("rpy","0 0 0")),relative_to=j.get("parent"))
        path = (source/"meshes"/m.get("mesh")).resolve(strict=True)
        xyz, rpy = vector(m.get("xyz")), vector(m.get("rpy"))
        bounds[name] = mesh_bounds(path,xyz,rpy)
        visual(link,"original_exoskeleton","mesh",path.as_uri(),xyz,
               FRAME if name=="base_link" else METAL,rpy)
        xx,xy,xz,yy,yz,zz = [float(m.get(k)) for k in ("ixx","ixy","ixz","iyy","iyz","izz")]
        parts[name] = [(float(m.get("mass")),np.zeros(3),np.array([[xx,xy,xz],[xy,yy,yz],[xz,yz,zz]]))]
    exo_mass = sum(v[0][0] for v in parts.values())
    hip_z = vector(joints["j_hip_r"].get("xyz"))[2]
    upper_body(links["base_link"],parts["base_link"],hip_z)
    for side, x in (("right",-.040),("left",.045)):
        lo, hi = bounds[side+"_foot"]
        if not (lo[0]<=x<=hi[0] and lo[1]<=SHOE_Y<=hi[1] and SOLE_BOTTOM<lo[2]<SOLE_BOTTOM+.020):
            raise ValueError(f"The {side} shoe no longer fits the upstream footplate: {lo}, {hi}")
        lower_body(links,parts,joints,side,x,mu)
    total = sum(write_inertia(links[name],p) for name,p in parts.items())
    total += arm(model,"r",1,hip_z) + arm(model,"l",-1,hip_z)
    assert math.isclose(total-exo_mass,HUMAN_MASS,abs_tol=1e-8)
    for name, j in joints.items():
        effort = j.get("effort")
        exo_limit = float(properties[effort[2:-1]] if effort.startswith("${") else effort)
        human_limit = 90 if name.startswith("j_foot") else 120
        revolute(model,name,j.get("parent"),j.get("child"),axis_xyz,j.get("lower"),j.get("upper"),
                 exo_limit+human_limit,arguments["joint_velocity"],arguments["joint_damping"])
    node(model,"plugin",filename="libWearerWalk.so",name="lle_walk::WearerWalk")
    node(model,"plugin",filename="libWearerWalk.so",name="lle_walk::WearerAudit")
    return sdf, total, exo_mass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source",required=True,type=Path,help="The upstream lle ROS package directory")
    parser.add_argument("--output",required=True,type=Path,help="Destination SDF")
    args = parser.parse_args()
    sdf, total, exo = create_world(args.source)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    ET.indent(sdf,space="  ")
    ET.ElementTree(sdf).write(args.output,encoding="utf-8",xml_declaration=True)
    print(f"{args.output}: assumed wearer {HUMAN_MASS:.3f} kg, source exoskeleton {exo:.5f} kg, total {total:.5f} kg")


if __name__ == "__main__":
    main()
