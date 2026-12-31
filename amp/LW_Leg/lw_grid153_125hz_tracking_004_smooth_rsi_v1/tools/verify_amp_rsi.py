#!/usr/bin/python3
"""Independently restore LW RSI states and compare them with raw OCS2 and published AMP data."""
import argparse
import csv
import hashlib
import json
import struct
from collections import Counter
from pathlib import Path

import numpy as np
import pinocchio as pin
from scipy.spatial.transform import Rotation

SUMS = "7f27f1cea493fffcb2418bb7d5c9c7e430655c61bfb4d5d04ec589c936f0a2dd"
FROZEN = "dad53bff79d60266bf64b5fee9982cd6cfa79010178838fc0b99ac6bfca69634"
JOINTS = [f"{s}_{j}_joint" for j in ("hip", "thigh", "shank", "foot") for s in ("right", "left")]
FEET = ["left_foot_link", "right_foot_link"]
FIELDS = dict(time=(), source_index=(), source_time=(), ground_height=(),
              root_pos=(3,), root_quat=(4,), root_lin_vel=(3,), root_ang_vel=(3,),
              joint_pos=(8,), joint_vel=(8,), joint_torque=(8,), inverse_dynamics_residual=(6,),
              foot_pos=(2, 3), foot_quat=(2, 4), foot_lin_vel=(2, 3), foot_ang_vel=(2, 3),
              foot_contact=(2,), foot_clearance=(2,), foot_contact_force=(2, 3), com_pos=(3,), com_vel=(3,))
COLUMNS = dict(heading_linear_mps=(0, 3), heading_angular_rad_s=(3, 6),
               joint_offset_rad=(6, 14), joint_velocity_rad_s=(14, 22), foot_position_m=(22, 28))
SEED = 153125
AMP_TOL = 1e-5
STATE_TOL = 1e-10


def require(test, reason):
    if not test:
        raise ValueError(reason)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_json(path):
    return json.loads(path.read_bytes())


def check_files(root):
    lines = (root / "SHA256SUMS").read_text().splitlines()
    for line in lines:
        expected, file = line.split("  ", 1)
        require(digest(root / file) == expected, f"{file}: checksum mismatch")
    return len(lines)


def rotation(q):
    return Rotation.from_quat(q[..., [1, 2, 3, 0]].reshape(-1, 4)).as_matrix().reshape(*q.shape[:-1], 3, 3)


def compare(maxima, key, a, b):
    err = float(np.abs(a - b).max())
    require(np.isfinite(err), f"Non-finite error for {key}")
    maxima[key] = max(err, maxima.get(key, 0.))


def amp_errors(stats, file, actual, expected):
    for name, (i, j) in COLUMNS.items():
        error = abs(actual[:, i:j] - expected[:, i:j])
        row = stats.setdefault(name, dict(max_abs=-1., elements=0, total_abs=0.))
        row["total_abs"] += float(error.sum())
        row["elements"] += error.size
        if error.max() > row["max_abs"]:
            frame, component = np.unravel_index(error.argmax(), error.shape)
            row.update(max_abs=float(error[frame, component]), amp_file=file, frame=int(frame),
                       amp_column=i + int(component))


def validate_schema(d, amp, item, n, release):
    for k, shape in FIELDS.items():
        expected = {"foot_contact": np.bool_, "source_index": np.int64}.get(k, np.float64)
        require(d[k].shape == (n, *shape) and d[k].dtype == expected, f"{k}: shape or dtype")
    for k, v in d.items():
        require(v.dtype.kind in "Uifb" and (v.dtype.kind == "U" or np.isfinite(v).all()), f"{k}: invalid data")
    for key in ("root_quat", "foot_quat"):
        q = d[key]
        require(abs(np.linalg.norm(q, axis=-1) - 1).max() < 1e-12, key + " norm")
        require(np.all((q[1:] * q[:-1]).sum(axis=-1) >= 0), key + " sign continuity")
    for k, v in amp.items():
        if k not in ("Frames", "FrameLayout", "RootVelocityFrame"):
            require(d[k].tolist() == v, f"{k}: original metadata mismatch")
    labels = dict(FormatVersion="lw_rsi_v1", WorldFrame="Z-up", RootVelocityFrame="world",
                  QuaternionOrder="wxyz", RotationConvention="link_to_world", RootVelocityPoint="base_link",
                  SourceAMPFile=item["amp_file"], SourceAMPSHA256=item["amp_sha256"], SourceURDFSHA256=FROZEN,
                  SourceRelease=release, SourceURDF="solver_provenance/LW.urdf", SourceFrameDuration=.005,
                  SourceDenseSHA256=item["source_sha256"]["dense.csv"], FrameDuration=.02, JointNames=JOINTS,
                  FootNames=FEET)
    for k, value in labels.items():
        require(d[k].tolist() == value, f"{k}: inconsistent convention or provenance")
    if amp["ClipType"] == "stand":
        require(not set(d).intersection(("WalkStart", "CruiseStart", "BrakeStart", "WalkStop", "StridePeriod"))
                and n == 41 and amp["LoopMode"] == "Wrap", "Unexpected stand phases")
    else:
        require(amp["StridePeriod"] == .8 and amp["LoopMode"] == "Clamp", "Unexpected episode clock")


class EstimateCheck:
    """Recompute the saved inverse-dynamics estimate using external joint wrenches."""
    def __init__(self, urdf):
        root = pin.JointModelComposite()
        root.addJoint(pin.JointModelTranslation())
        root.addJoint(pin.JointModelSphericalZYX())
        m = self.model = pin.buildModelFromUrdf(str(urdf), root)
        self.data = m.createData()
        self.order = [m.joints[m.getJointId(j)].idx_v for j in JOINTS] + list(range(6))
        self.contacts = [m.frames[m.getFrameId(s + "_" + p + "_link")]
                         for p in ("toe", "heel") for s in ("left", "right")]

    def recompute(self, raw, idx):
        mode = raw[:, 1]
        # One-sided differences at both ends of each constant-mode interval.
        prev = np.maximum(idx - 1, 0)
        after = np.minimum(idx + 1, len(raw) - 1)
        prev = np.where(mode[prev] == mode[idx], prev, idx)
        after = np.where(mode[after] == mode[idx], after, idx)
        require(np.all(after > prev), "Single-sample contact interval")
        acc = (raw[after, 16:30] - raw[prev, 16:30]) / ((after - prev)[:, None] * .005)
        m, d = self.model, self.data
        loads = pin.StdVec_Force()
        for _ in range(m.njoints):
            loads.append(pin.Force.Zero())
        result = np.empty((len(idx), 14))
        for i, row in enumerate(raw[idx]):
            q, v = row[2:16], row[16:30]
            pin.forwardKinematics(m, d, q)
            for j, contact in enumerate(self.contacts):
                parent = contact.parentJoint
                local = d.oMi[parent].rotation.T @ row[30 + 3*j:33 + 3*j]
                load = pin.Force(local, pin.skew(contact.placement.translation) @ local)
                # Toe and heel share a parent joint. Reset each foot at the first (toe) load.
                loads[parent] = load if j < 2 else loads[parent] + load
            result[i] = pin.rnea(m, d, q, v, acc[i], loads)[self.order]
        return result


def check_source(d, item, source, episode, errors, estimate):
    n = len(d["time"])
    vx, _, wz = item["command"]
    folder = source / "rollouts" / f"vx{vx:.6g}_wz{wz:.6g}"
    require(item["raw_directory"] == str(folder.relative_to(source)), "Rollout path mismatch")
    for name in ("settings.json", "request.json", "inverse_dynamics.csv", "dense.csv"):
        require(digest(folder / name) == item["source_sha256"][name], name + " checksum")
    require(episode["dense_sha256"] == item["source_sha256"]["dense.csv"]
            and episode["task_sha256"] == item["task_sha256"]
            and episode["rollout_backend_sha256"] == item["solver_sha256"], "Solver provenance")
    cfg, req = [read_json(folder / f) for f in ("settings.json", "request.json")]
    raw, inv = [np.loadtxt(folder / f, skiprows=1, delimiter=",") for f in ("dense.csv", "inverse_dynamics.csv")]
    require(np.isfinite(raw).all() and np.isfinite(inv).all() and len(raw) == item["raw_rows"] == req["samples"],
            "Incomplete source")
    require(np.array_equal(raw[:, 0], inv[:, 0]) and abs(raw[:, 0] - np.arange(len(raw)) / 200).max() < 1e-10,
            "Original 200 Hz clock")
    idx = np.arange(0 if any(item["command"]) else 800, len(raw), 4)
    require(len(idx) == n and item["last_index"] == idx[-1] == len(raw) - 1
            and item["first_index"] == idx[0] and np.array_equal(idx, d["source_index"]), "Invalid sample indices")
    require(np.array_equal(d["source_time"], raw[idx, 0]) and abs(d["time"] - np.arange(n) / 50).max() < 1e-12,
            "Invalid clip time")
    require(cfg["contact_names"] == ["left_toe_link", "right_toe_link", "left_heel_link", "right_heel_link"]
            and req["command"] == item["command"] == d["Command"].tolist(), "Command or contact order")
    schedule = np.asarray(req["modes"])[np.searchsorted(req["event_times"], raw[:, 0] + 1e-7, side="right")]
    mode = 2 * d["foot_contact"][:, 0] + d["foot_contact"][:, 1]
    events = np.flatnonzero(np.diff(schedule)) + 1
    require(np.array_equal(schedule, raw[:, 1]) and np.array_equal(mode, schedule[idx])
            and np.array_equal(events, idx[np.flatnonzero(np.diff(mode)) + 1]), "Contact event mismatch")
    q, v, force = raw[idx, 2:16], raw[idx, 16:30], raw[idx, 30:42].reshape(n, 4, 3)
    order = [cfg["joint_names"].index(j) for j in JOINTS]
    compare(errors, "joint_pos", q[:, 6:][:, order], d["joint_pos"])
    compare(errors, "joint_vel", v[:, 6:][:, order], d["joint_vel"])
    compare(errors, "root_pos", q[:, :3], d["root_pos"])
    compare(errors, "root_rotation", Rotation.from_euler("ZYX", q[:, 3:6]).as_matrix(), rotation(d["root_quat"]))
    compare(errors, "root_lin_vel", v[:, :3], d["root_lin_vel"])
    # World angular velocity = sum of the instantaneous yaw, pitch and roll axes times their rates.
    yaw = Rotation.from_euler("Z", q[:, 3])
    pitch = Rotation.from_euler("Y", q[:, 4])
    omega = ((yaw * pitch).apply(v[:, 5:6] * [1, 0, 0]) + yaw.apply(v[:, 4:5] * [0, 1, 0])
             + v[:, 3:4] * [0, 0, 1])
    compare(errors, "root_ang_vel", omega, d["root_ang_vel"])
    compare(errors, "foot_force", force.reshape(n, 2, 2, 3).sum(axis=1), d["foot_contact_force"])
    compare(errors, "torque_estimate", inv[idx, 1:9], d["joint_torque"])
    compare(errors, "inverse_dynamics_residual", inv[idx, 9:], d["inverse_dynamics_residual"])
    recomputed = estimate.recompute(raw, idx)
    compare(errors, "torque_recomputed", recomputed[:, :8], d["joint_torque"])
    compare(errors, "residual_recomputed", recomputed[:, 8:], d["inverse_dynamics_residual"])
    require(np.all(d["ground_height"] == 0.), "Expected z=0 reference plane")


class FreeBase:
    """Use the quaternion free flyer and LOCAL twists independently of the solver coordinates."""
    def __init__(self, path):
        m = pin.buildModelFromUrdf(str(path), pin.JointModelFreeFlyer())
        if m.existJointName("left_wheel_joint"):
            # Restore the upstream model with both continuous wheels at their neutral positions.
            wheels = [m.getJointId(s + "_wheel_joint") for s in ("left", "right")]
            m = pin.buildReducedModel(m, wheels, pin.neutral(m))
        self.model = m
        self.data = m.createData()
        require((m.nq, m.nv) == (15, 14), "Expected eight actuated joints")
        self.iq = [m.joints[m.getJointId(j)].idx_q for j in JOINTS]
        self.iv = [m.joints[m.getJointId(j)].idx_v for j in JOINTS]
        self.links = [m.getFrameId(name) for name in ["base_link", *FEET]]
        self.limits = (m.lowerPositionLimit[self.iq], m.upperPositionLimit[self.iq], m.velocityLimit[self.iv])

    def restore(self, d, indices):
        m, data = self.model, self.data
        n = len(indices)
        q, v = np.empty((n, m.nq)), np.empty((n, m.nv))
        q[:, :3] = d["root_pos"][indices]
        q[:, 3:7] = d["root_quat"][indices][:, [1, 2, 3, 0]]
        q[:, self.iq], v[:, self.iv] = d["joint_pos"][indices], d["joint_vel"][indices]
        inv = Rotation.from_quat(q[:, 3:7]).inv()
        v[:, :3] = inv.apply(d["root_lin_vel"][indices])
        v[:, 3:6] = inv.apply(d["root_ang_vel"][indices])
        xyz, rot = np.empty((n, 3, 3)), np.empty((n, 3, 3, 3))
        twist, com = np.empty((n, 3, 6)), np.empty((n, 6))
        for i in range(n):
            pin.forwardKinematics(m, data, q[i], v[i])
            pin.updateFramePlacements(m, data)
            pin.centerOfMass(m, data, pin.KinematicLevel.VELOCITY)
            com[i, :3], com[i, 3:] = data.com[0], data.vcom[0]
            for k, frame in enumerate(self.links):
                placement = data.oMf[frame]
                xyz[i, k], rot[i, k] = placement.translation, placement.rotation
                local = pin.getFrameVelocity(m, data, frame, pin.LOCAL)
                twist[i, k, :3] = placement.rotation @ local.linear
                twist[i, k, 3:] = placement.rotation @ local.angular
        return xyz, rot, twist, com


def reconstruct(xyz, rot, twists, d):
    forward = rot[:, 0, :, 0].copy()
    forward[:, 2] = 0.
    forward /= np.linalg.norm(forward, axis=1, keepdims=True)
    up = np.tile([0., 0., 1.], (len(forward), 1))
    heading = np.stack([forward, np.cross(up, forward), up], axis=1)
    heading_twist = np.einsum("nij,nkj->nki", heading, twists[:, 0].reshape(-1, 2, 3))
    feet_local = (xyz[:, 1:] - xyz[:, :1]) @ rot[:, 0]
    amp = np.column_stack((heading_twist.reshape(-1, 6), d["joint_pos"] - d["NominalJointPositions"],
                           d["joint_vel"], feet_local.reshape(-1, 6)))
    return amp, heading[:, 1]


def vertices(path):
    # Both pinned collision meshes have identity origin and unit scale in LW.urdf.
    triangles = struct.iter_unpack("<12fH", path.read_bytes()[84:])
    return np.unique(np.array([row[3:12] for row in triangles]).reshape(-1, 3), axis=0)


def clearance(xyz, rot, soles):
    # Brute force all vertices, chunked so memory is independent of episode length.
    gap = xyz[:, 1:, 2].copy()
    for j, points in enumerate(soles):
        for start in range(0, len(xyz), 64):
            ix = slice(start, start + 64)
            gap[ix, j] += np.min(rot[ix, j + 1, 2] @ points.T, axis=1)
    return gap


def check_restore(results, d, ix, soles, errors, check_com):
    xyz, rot, twists, com = results
    for k, name in enumerate(("root", "foot")):
        key = 0 if not k else slice(1, 3)
        compare(errors, name + "_position_fk", xyz[:, key], d[name + "_pos"][ix])
        compare(errors, name + "_rotation_fk", rot[:, key], rotation(d[name + "_quat"][ix]))
        compare(errors, name + "_linear_fk", twists[:, key, :3], d[name + "_lin_vel"][ix])
        compare(errors, name + "_angular_fk", twists[:, key, 3:], d[name + "_ang_vel"][ix])
    compare(errors, "signed_clearance", clearance(xyz, rot, soles), d["foot_clearance"][ix])
    if check_com:
        compare(errors, "com_pos", com[:, :3], d["com_pos"][ix])
        compare(errors, "com_vel", com[:, 3:], d["com_vel"][ix])


def sample_frames(d, rng, strata):
    contact = d["foot_contact"]
    n = len(contact)
    if d["ClipType"] == "stand":
        groups = {"stand": np.ones(n, dtype=bool)}
    else:
        changes = np.r_[False, np.any(np.diff(contact, axis=0), axis=1)]
        landings = np.r_[False, (contact[1:] & ~contact[:-1]).any(axis=1)]
        groups = {"left_support": contact[:, 0] & ~contact[:, 1],
                  "right_support": ~contact[:, 0] & contact[:, 1],
                  "double_support": contact.all(axis=1), "switch": changes, "landing": landings}
        for j, name in enumerate(("left", "right")):
            groups[name + "_mid_swing"] = ~contact[:, j] & (d["foot_clearance"][:, j] > .04)
        bounds = [0] + [round(float(d[k]) * 50) for k in ("WalkStart", "CruiseStart", "BrakeStart", "WalkStop")] + [n]
        for k, name in enumerate(("initial", "accelerate", "cruise", "brake", "final")):
            groups[name] = (np.arange(n) >= bounds[k]) & (np.arange(n) < bounds[k + 1])
    selected = []
    for name, mask in groups.items():
        candidates = np.flatnonzero(mask)
        require(len(candidates), "Empty random sample stratum " + name)
        ix = rng.choice(candidates, size=min(2, len(candidates)), replace=False)
        selected.extend(ix)
        strata[name] += len(ix)
    return np.unique(selected)


def swing_timing(contact, frame, foot):
    if frame and contact[frame - 1, foot]:
        return "first_swing_frame"
    if frame > 1 and contact[frame - 2, foot]:
        return "second_swing_frame"
    if frame + 1 < len(contact) and contact[frame + 1, foot]:
        return "last_frame_before_landing"
    return "other_swing_frame"


class MuJoCoCheck:
    def __init__(self, scene):
        import mujoco as mj
        self.mj = mj
        m = self.model = mj.MjModel.from_xml_path(str(scene.resolve()))
        self.data = mj.MjData(m)
        self.bodies = [m.body(x).id for x in ["base_link", *FEET]]
        require(m.jnt_type[0] == mj.mjtJoint.mjJNT_FREE and m.jnt_bodyid[0] == self.bodies[0],
                "Expected a free base_link")
        joints = [m.joint(j).id for j in JOINTS]
        self.iq, self.iv = m.jnt_qposadr[joints], m.jnt_dofadr[joints]
        self.info = dict(version=mj.__version__, scene=scene.name, scene_sha256=digest(scene),
                         frames=0, max_errors={}, integration_steps=0, pd_tracking=False)
        self.floor = m.geom("floor").id
        self.foot_geoms = [m.geom(side + "_foot_collision").id for side in ("left", "right")]
        self.info["floor_diagnostics"] = dict(stance_feet=0, stance_without_contact=0, swing_feet=0,
                                             swing_with_contact=0, swing_contact_by_time=Counter(),
                                             frames_with_other_ground_contact=0)
        if scene.with_name("LW.xml").exists():
            self.info["lw_xml_sha256"] = digest(scene.with_name("LW.xml"))

    def restore(self, d, ix, expected):
        mj, m, state = self.mj, self.model, self.data
        xyz, rot, twists, _ = expected
        errors = self.info["max_errors"]
        for j, frame in enumerate(ix):
            # Unobserved wheels stay at the scene defaults and never enter the RSI files.
            mj.mj_resetData(m, state)
            state.qpos[:3], state.qpos[3:7] = d["root_pos"][frame], d["root_quat"][frame]
            state.qvel[:3] = d["root_lin_vel"][frame]
            state.qvel[3:6] = rotation(d["root_quat"][frame]).T @ d["root_ang_vel"][frame]
            state.qpos[self.iq], state.qvel[self.iv] = d["joint_pos"][frame], d["joint_vel"][frame]
            mj.mj_forward(m, state)
            # The instantaneous collision pairs can differ from the planned support mask.
            hits = {int(g) for c in state.contact if self.floor in c.geom for g in c.geom if g != self.floor}
            counts = self.info["floor_diagnostics"]
            counts["frames_with_other_ground_contact"] += int(bool(hits.difference(self.foot_geoms)))
            for foot, geom in enumerate(self.foot_geoms):
                if d["foot_contact"][frame, foot]:
                    counts["stance_feet"] += 1
                    counts["stance_without_contact"] += int(geom not in hits)
                else:
                    counts["swing_feet"] += 1
                    counts["swing_with_contact"] += int(geom in hits)
                    if geom in hits:
                        counts["swing_contact_by_time"][swing_timing(d["foot_contact"], frame, foot)] += 1
            for k, body in enumerate(self.bodies):
                name = "root" if k == 0 else "foot"
                velocity = np.empty(6)
                mj.mj_objectVelocity(m, state, mj.mjtObj.mjOBJ_XBODY, body, velocity, 0)
                compare(errors, name + "_pos", state.xpos[body], xyz[j, k])
                compare(errors, name + "_rot", state.xmat[body].reshape(3, 3), rot[j, k])
                compare(errors, name + "_lin_vel", velocity[3:], twists[j, k, :3])
                compare(errors, name + "_ang_vel", velocity[:3], twists[j, k, 3:])
            self.info["frames"] += 1


def physical_metrics(d, fk, lateral, amp, file, original, updated, warnings):
    xyz, rot, twists, _ = fk
    contact, gap = d["foot_contact"], d["foot_clearance"]
    mode = 2 * contact[:, 0] + contact[:, 1]
    n = len(mode)
    require(np.all(mode > 0), "Flight mode in a walking clip")
    # Match the generator's signed toe/heel midpoint width and active-point slip convention.
    arms = np.einsum("ntij,kj->ntki", rot[:, 1:], [[-.065, 0, .07], [.065, 0, .07]])
    mid = xyz[:, 1:] + arms.mean(axis=2)
    width = ((mid[:, 0] - mid[:, 1]) * lateral).sum(axis=1)
    point_vel = twists[:, 1:, None, :3] + np.cross(twists[:, 1:, None, 3:], arms)
    slip = np.linalg.norm(point_vel[contact][..., :2], axis=2)
    pos, vel = d["joint_pos"], d["joint_vel"]
    ypr = Rotation.from_matrix(rot[:, 0]).as_euler("ZYX")
    ypr[:, 0] = np.unwrap(ypr[:, 0])
    axes = [0, 1, 5]
    first, last = 0, n
    if d["ClipType"] == "episode":
        first, last = (round(float(d[k]) * 50) for k in ("CruiseStart", "BrakeStart"))
    means = amp[first:last, axes].mean(axis=0)
    err = means - d["Command"]
    vx, vy, wz = d["Command"]
    row = dict(amp_file=file, vx=vx, vy=vy, wz=wz, frames=n, first_measured=first, end_exclusive=last,
               vx_mean=means[0], vy_mean=means[1], wz_mean=means[2],
               vx_abs_error=abs(err[0]), vy_abs_error=abs(err[1]), wz_abs_error=abs(err[2]),
               left_only=int((mode == 2).sum()), right_only=int((mode == 1).sum()), both=int((mode == 3).sum()),
               contact_changes=int(np.count_nonzero(np.diff(mode))),
               stance_min_m=gap[contact].min(), stance_max_m=gap[contact].max(),
               stance_above_ground=int((gap[contact] > 0).sum()),
               stance_below_minus_5mm=int((gap[contact] < -.005).sum()),
               slip_rms_mps=np.sqrt(np.mean(slip**2)), slip_peak_mps=slip.max(),
               width_min_m=width.min(), width_mean_m=width.mean(), width_max_m=width.max(),
               max_est_torque_nm=np.abs(d["joint_torque"]).max(),
               max_residual_force_n=abs(d["inverse_dynamics_residual"][:, :3]).max(),
               max_residual_rotational_generalized=abs(d["inverse_dynamics_residual"][:, 3:]).max())
    for name, v in zip(("root_z_m", "yaw_rad", "pitch_rad", "roll_rad"), (xyz[:, 0, 2], *ypr.T)):
        row[name + "_min"], row[name + "_max"] = v.min(), v.max()
    for name, model in (("source", original), ("updated", updated)):
        lower, upper, speed = model.limits
        row[name + "_position_margin_rad"] = min(np.min(pos - lower), np.min(upper - pos))
        row[name + "_velocity_margin_rad_s"] = np.min(speed - abs(vel))
    for j, side in enumerate(("left", "right")):
        c = contact[:, j]
        lands = np.flatnonzero(c[1:] & ~c[:-1]) + 1
        lifts = np.flatnonzero(~c[1:] & c[:-1]) + 1
        require(len(lands) == len(lifts) and np.all(np.diff(lands) == 40), f"{side} stride timing")
        row[side + "_landings"] = len(lands)
        row[side + "_swing_max_m"] = gap[~c, j].max() if len(lands) else None
        row[side + "_stance_min_m"] = gap[c, j].min()
        for k in np.flatnonzero(c & (gap[:, j] < -.005)):
            warnings.append(dict(file=file, frame=int(k), foot=side, clearance_m=float(gap[k, j])))
    return {k: v.item() if isinstance(v, np.generic) else v for k, v in row.items()}


def summary(rows, stance):
    totals = {key: sum(r[key] for r in rows) for key in
              ("frames", "left_only", "right_only", "both", "contact_changes", "left_landings",
               "right_landings", "stance_above_ground", "stance_below_minus_5mm")}
    totals["fractions"] = {k: totals[k] / totals["frames"] for k in ("left_only", "right_only", "both")}
    totals["stance_foot_samples"] = len(stance)
    totals["median_stance_clearance_m"] = float(np.median(stance))
    totals["extrema"] = {}
    for k in rows[0]:
        if k.endswith("_min") or "_margin_" in k or "_min_m" in k:
            pick = min
        elif k.endswith(("_max", "_max_m", "_abs_error")) or k.startswith(("slip_", "max_")):
            pick = max
        else:
            continue
        worst = pick((r for r in rows if r[k] is not None), key=lambda r: r[k])
        totals["extrema"][k] = dict(value=worst[k], amp_file=worst["amp_file"])
    return totals


def verify(source, package, assets, scene, published_only=False):
    manifest = read_json(package / "manifest.json")
    require(digest(source / "SHA256SUMS") == SUMS == manifest["source_sha256sums"], "Wrong AMP release")
    require(digest(source / "report.json") == manifest["report_sha256"], "Solver report checksum")
    source_count = check_files(source)
    episodes = {e["motion"]["file"]: e for e in read_json(source / "report.json")["episodes"]}
    frozen = source / "solver_provenance/LW.urdf"
    current = assets / "LW.urdf"
    require(digest(frozen) == FROZEN == manifest["urdf_sha256"], "Expected the original solver URDF")
    require(digest(current) == "b1b4b45a5825c2732410ced7e5a284075c97ef867fcd40f0edd41ff7b754d09c",
            "Expected the upstream continuous-wheel model paired with this release")
    original, updated = FreeBase(frozen), FreeBase(current)
    estimate = EstimateCheck(frozen)
    soles = []
    for side in ("left", "right"):
        path = assets / "meshes" / (side + "_foot.stl")
        require(digest(path) == manifest["mesh_sha256"][path.name], "Collision mesh checksum")
        soles.append(vertices(path))
    require(manifest["format_version"] == "lw_rsi_v1" and manifest["joint_names"] == JOINTS
            and manifest["foot_names"] == FEET and manifest["frame_duration"] == .02
            and manifest["source_dt"] == .005 and manifest["sample_stride"] == 4, "Manifest schema")
    items = manifest["trajectories"]
    names = {p.name for p in (source / "motion_amp_expert").glob("*.txt")}
    npz_names = {p.name for p in (package / "motion_rsi").glob("*.npz")}
    require(len(names) == manifest["clips"] == len(items) == 153
            and names == set(episodes) == {e["amp_file"] for e in items}
            and npz_names == {Path(f).with_suffix(".npz").name for f in names}, "Clip inventory")
    grid = {(i/10, 0, z) for i in range(-8, 9) for z in (0., -.1, .1, -.15, .15, -.25, .25, -.35, .35)}
    require({tuple(i["command"]) for i in items} == grid, "Command grid")
    rng = np.random.default_rng(SEED)
    mj = MuJoCoCheck(scene) if scene else None
    errors, amp_stats, updated_errors = {}, {}, {}
    rows, warnings, stance, failures = [], [], [], []
    samples, strata, below_ground = {}, Counter(), Counter()
    for item in items:
        name = item["amp_file"]
        txt = source / "motion_amp_expert" / name
        path = package / "motion_rsi" / txt.with_suffix(".npz").name
        require(str(path.relative_to(package)) == item["file"] and digest(path) == item["sha256"], f"{path} checksum")
        require(digest(txt) == item["amp_sha256"], f"{name} checksum")
        amp = read_json(txt)
        n = item["frames"]
        expected = np.asarray(amp["Frames"])
        require(expected.shape == (n, 28) and np.isfinite(expected).all(), name + " AMP frames")
        try:
            with np.load(path, allow_pickle=False) as f:
                d = {k: f[k] for k in f.files}
            validate_schema(d, amp, item, n, manifest["source_release"])
            ep = episodes[name]
            ix = np.arange(item["first_index"], item["last_index"] + 1, 4)
            require(ep["accepted"] and ep["source"] == {"003": "preserved_003", "high": "selected_004_pilot"}.get(ep["attempt"], "new_solve")
                    and ep["settings_sha256"] == item["source_sha256"]["settings.json"]
                    and ep["request_sha256"] == item["source_sha256"]["request.json"]
                    and (ep["source"] != "preserved_003" or ep["dense_sha256"] == ep["parent_dense_sha256"])
                    and ep["command"] == item["command"] == d["Command"].tolist()
                    and ep["dense_sha256"] == item["source_sha256"]["dense.csv"]
                    and ep["task_sha256"] == item["task_sha256"]
                    and ep["rollout_backend_sha256"] == item["solver_sha256"], name + " provenance")
            require(np.array_equal(ix, d["source_index"]) and ix[-1] == item["raw_rows"] - 1
                    and abs(ix / 200 - d["source_time"]).max() < 1e-10
                    and abs(d["time"] - np.arange(n) / 50).max() < 1e-12, name + " sampling")
            if not published_only:
                check_source(d, item, source, ep, errors, estimate)
            full = np.arange(n)
            restored = original.restore(d, full)
            check_restore(restored, d, full, soles, errors, True)
            actual, lateral = reconstruct(*restored[:3], d)
            amp_errors(amp_stats, name, actual, expected)
            row = physical_metrics(d, restored, lateral, actual, name, original, updated, warnings)
            rows.append(row)
            stance.append(d["foot_clearance"][d["foot_contact"]])
            for k, foot in np.argwhere(~d["foot_contact"] & (d["foot_clearance"] < 0)):
                below_ground[swing_timing(d["foot_contact"], k, foot)] += 1
            ix = sample_frames(d, rng, strata)
            samples[name] = ix.tolist()
            check_restore(updated.restore(d, ix), d, ix, soles, updated_errors, True)
            if mj:
                mj.restore(d, ix, [a[ix] for a in restored])
        except Exception as exc:
            raise ValueError(f"{name}: {exc}") from exc
        if len(rows) % 25 == 0:
            print(f"Restored {len(rows)} / {len(items)}", flush=True)
    physical = summary(rows, np.concatenate(stance))
    require(physical["frames"] == manifest["frames"] == 109353, "Frame count")
    for field, stats in amp_stats.items():
        stats["mean_abs"] = stats.pop("total_abs") / stats["elements"]
        if stats["max_abs"] > AMP_TOL:
            failures.append(f"AMP {field} max error exceeds {AMP_TOL}")
    for model, maxima in (("source", errors), ("updated", updated_errors)):
        for k, diff in maxima.items():
            if diff > STATE_TOL:
                failures.append(f"{model} {k} max error {diff} exceeds {STATE_TOL}")
    if mj and max(mj.info["max_errors"].values()) > AMP_TOL:
        failures.append("MuJoCo sampled FK mismatch")
    for r in rows:
        if r["vx_abs_error"] >= .01 or r["wz_abs_error"] >= .01:
            failures.append(r["amp_file"] + " command tracking")
        if r["width_min_m"] < .38 or r["slip_rms_mps"] > .03:
            failures.append(r["amp_file"] + " width or contact-point slip")
        if min(v for k, v in r.items() if "_margin_" in k) < -1e-7:
            failures.append(r["amp_file"] + " joint limits")
    require(check_files(source) == source_count and digest(source / "SHA256SUMS") == SUMS,
            "Published files changed during verification")
    return dict(passed=not failures, failures=failures, raw_states_checked=not published_only,
                scope="Kinematic restoration only, no integration",
                script_sha256=digest(Path(__file__)), pinocchio=pin.__version__, numpy=np.__version__,
                source_sha256sums=SUMS, published_files_checked_before_and_after=source_count,
                original_model_sha256=FROZEN, updated_model_sha256=digest(current),
                clips=len(items), raw_frames=sum(e["raw_rows"] for e in items), frames=physical["frames"],
                frame_index_base=0, amp_tolerance=AMP_TOL, state_tolerance=STATE_TOL,
                amp_reconstruction=amp_stats, source_max_abs_errors=errors, physical=physical,
                diagnostics=dict(stance_clearance_below_minus_5mm=warnings,
                                 swing_foot_samples=physical["left_only"] + physical["right_only"],
                                 swing_clearance_below_zero_by_time=below_ground,
                                 interpretation="Signed STL deviations are preserved, not a new acceptance gate."),
                random_restore=dict(seed=SEED, unique_frames=sum(map(len, samples.values())),
                                    strata_before_deduplication=strata, updated_model_max_abs_errors=updated_errors,
                                    mujoco=mj.info if mj else None, frames_by_amp_file=samples)), rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True, help="AMP root with raw states, or use --published-only on the archived pair")
    parser.add_argument("--package", type=Path, required=True, help="RSI output from export_amp_rsi.py")
    parser.add_argument("--assets", type=Path, default=None)
    parser.add_argument("--mujoco-scene", type=Path, help="Optional LW MJCF scene for sampled mj_forward checks")
    parser.add_argument("--published-only", action="store_true",
                        help="Read-only check of the published pair without the local 200 Hz solver logs")
    parser.add_argument("--write-reports", action="store_true", help="Create reports in a new, unsealed package")
    args = parser.parse_args()
    if args.assets is None:
        args.assets = args.source / "solver_provenance/foot2"
    if args.published_only and args.write_reports:
        parser.error("Generating release reports requires the original 200 Hz solver logs.")
    package = args.package.resolve()
    output, table = package / "rsi_verification.json", package / "rsi_statistics.csv"
    if args.write_reports and any(p.exists() for p in (output, table, package / "SHA256SUMS")):
        parser.error("Reports already exist or package is sealed. Omit --write-reports for read-only verification.")
    if (package / "SHA256SUMS").exists():
        check_files(package)
    report, rows = verify(args.source.resolve(), package, args.assets, args.mujoco_scene, args.published_only)
    if args.write_reports:
        output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
        with table.open("x", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
    print(json.dumps({key: report[key] for key in ("passed", "clips", "frames", "failures", "raw_states_checked")}))
    for field, stats in report["amp_reconstruction"].items():
        print(field, stats)
    if not report["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
