#!/usr/bin/python3
"""Create LW RSI v1 from the frozen 200 Hz OCS2 states, without running a solver."""
import argparse
import hashlib
import io
import json
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pinocchio as pin
import scipy
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

RELEASE = "lw_grid153_125hz_tracking_003_foot2_heading_velocity"
CHECKSUM = "2f3d74be2b956f65c8a2e08269e5baee0e54c77a1be56e3ceac334eba4d74a2b"
REPORT = "6317ace834932d3027540092319b9e636e88f3361bd6a7633af9b19dff4f8580"
URDF = "dad53bff79d60266bf64b5fee9982cd6cfa79010178838fc0b99ac6bfca69634"
MESHES = {
    "left_foot.stl": "2949d2849a1a7fa9c755dced9937b8cafcacc06f307fbe4245b5f142d837b122",
    "right_foot.stl": "7f0cee22d9236cfdf02535665053204d5a3faf253e065351a00510ad3090cbba",
}
FEET = ["left_foot_link", "right_foot_link"]
POINTS = ["left_toe_link", "right_toe_link", "left_heel_link", "right_heel_link"]
DT = .005
STEP = 4


def checked(path, digest):
    blob = path.read_bytes()
    if hashlib.sha256(blob).hexdigest() != digest:
        raise ValueError(f"Source checksum mismatch: {path}")
    return blob


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def published_hashes(source):
    hashes = {}
    for line in checked(source / "SHA256SUMS", CHECKSUM).decode().splitlines():
        digest, name = line.split("  ", 1)
        checked(source / name, digest)
        if name.startswith("motion_amp_expert/"):
            hashes[Path(name).name] = digest
    if set(hashes) != {f.name for f in (source / "motion_amp_expert").glob("*.txt")}:
        raise ValueError("AMP inventory differs from published release")
    return hashes


def collision_vertices(urdf, meshes):
    # Height is a linear functional, so extrema of the mesh lie on its convex hull.
    facets = np.dtype([("normal", "<f4", 3), ("xyz", "<f4", (3, 3)), ("attribute", "<u2")])
    tree = ET.parse(urdf)
    for foot in FEET:
        collision, = tree.findall(f"./link[@name='{foot}']/collision")
        geom = collision.find("geometry/mesh")
        name = Path(geom.get("filename")).name
        data = checked(meshes / name, MESHES[name])
        if len(data) != 84 + 50 * int.from_bytes(data[80:84], "little"):
            raise ValueError(f"Invalid binary STL: {name}")
        points = np.frombuffer(data, dtype=facets, offset=84)["xyz"].reshape(-1, 3)
        points = np.unique(points, axis=0).astype(float)
        origin = collision.find("origin")
        scale = np.fromstring(geom.get("scale", "1 1 1"), sep=" ")
        rot = Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" "))
        xyz = np.fromstring(origin.get("xyz"), sep=" ")
        yield rot.apply(scale * points[ConvexHull(points).vertices]) + xyz


def wxyz(matrices):
    quat = Rotation.from_matrix(matrices).as_quat()[:, [3, 0, 1, 2]]
    quat /= np.linalg.norm(quat, axis=1, keepdims=True)
    if quat[0, 0] < 0:
        quat[0] *= -1
    flip = np.sum(quat[1:] * quat[:-1], axis=1) < 0
    quat[1:] *= np.cumprod(np.where(flip, -1., 1.))[:, None]
    return quat


class SolverModel:
    def __init__(self, urdf, meshes):
        checked(urdf, URDF)
        root = pin.JointModelComposite()
        root.addJoint(pin.JointModelTranslation())
        root.addJoint(pin.JointModelSphericalZYX())
        m = self.model = pin.buildModelFromUrdf(str(urdf), root)
        self.data = m.createData()
        self.frames = [m.getFrameId(link) for link in ["base_link", *FEET]]
        self.hulls = list(collision_vertices(urdf, meshes))
        if (m.nq, m.nv) != (14, 14) or max(self.frames) >= m.nframes:
            raise ValueError("Expected the fixed-wheel LW composite root model")

    def evaluate(self, q, v):
        n = len(q)
        pos = np.empty((n, 3, 3))
        rotations = np.empty((n, 3, 3, 3))
        twists = np.empty((n, 3, 6))
        com, dcom = np.empty((n, 3)), np.empty((n, 3))
        m, d = self.model, self.data
        for i, (qi, vi) in enumerate(zip(q, v)):
            # This overload runs FK with q,v including the ZYX rate mapping.
            com[i] = pin.centerOfMass(m, d, qi, vi)
            dcom[i] = d.vcom[0]
            pin.updateFramePlacements(m, d)
            for j, frame in enumerate(self.frames):
                pos[i, j] = d.oMf[frame].translation
                rotations[i, j] = d.oMf[frame].rotation
                twists[i, j] = pin.getFrameVelocity(m, d, frame, pin.LOCAL_WORLD_ALIGNED).vector
        quats = [wxyz(rotations[:, j]) for j in range(3)]
        # The historical reference plane is world z=0. Preserve signed penetration.
        clearance = np.column_stack([
            pos[:, j, 2] + (rotations[:, j, 2, :] @ vertices.T).min(axis=1)
            for j, vertices in enumerate(self.hulls, start=1)])
        return dict(root_pos=pos[:, 0], root_quat=quats[0],
                    root_lin_vel=twists[:, 0, :3], root_ang_vel=twists[:, 0, 3:],
                    foot_pos=pos[:, 1:], foot_quat=np.stack(quats[1:], axis=1),
                    foot_lin_vel=twists[:, 1:, :3], foot_ang_vel=twists[:, 1:, 3:],
                    foot_clearance=clearance, ground_height=np.full(n, 0.),
                    com_pos=com, com_vel=dcom)


def read_table(blob, columns):
    buf = io.BytesIO(blob)
    if buf.readline().decode().strip().split(",") != columns:
        raise ValueError("Unexpected CSV column order")
    a = np.loadtxt(buf, delimiter=",")
    if a.shape[1] != len(columns) or not np.isfinite(a).all():
        raise ValueError("Invalid CSV state or shape")
    return a


def export_clip(source, motions, solver, entry, amp_sha):
    motion = entry["motion"]
    name = motion["file"]
    header = json.loads(checked(source / "motion_amp_expert" / name, amp_sha))
    frames = np.asarray(header.pop("Frames"))
    vx, _, wz = entry["command"]
    directory = source / "rollouts" / f"vx{vx:.6g}_wz{wz:.6g}"
    files = {f: sha(directory / f) for f in ("inverse_dynamics.csv", "request.json", "settings.json")}
    files["dense.csv"] = entry["dense_sha256"]
    cfg = json.loads(checked(directory / "settings.json", files["settings.json"]))
    req = json.loads(checked(directory / "request.json", files["request.json"]))
    joints = header["JointNames"]
    if (list(solver.model.names)[2:] != cfg["joint_names"] or cfg["contact_names"] != POINTS
            or header["FootNames"] != FEET or header["Command"] != req["command"]
            or req["command"] != entry["command"]
            or cfg["sample_dt"] != DT or cfg["frame_dt"] != STEP * DT
            or header["FrameDuration"] != STEP * DT or not entry["accepted"]):
        raise ValueError(f"{name}: incompatible model or sampling settings")
    order = [cfg["joint_names"].index(j) for j in joints]
    fields = [f"{k}{i}" for k, n in (("q", 14), ("v", 14), ("f", 12)) for i in range(n)]
    raw = read_table(checked(directory / "dense.csv", files["dense.csv"]),
                     ["time", "mode", *fields, "dynamics_sse", "equality_sse", "inequality_sse"])
    inv = read_table(checked(directory / "inverse_dynamics.csv", files["inverse_dynamics.csv"]),
                     ["time", *joints, *(f"residual_{j}" for j in range(6))])
    t = raw[:, 0]
    phases = np.searchsorted(req["event_times"], t + 1e-7, side="right")
    if (len(raw) != req["samples"] or not np.allclose(t, DT * np.arange(len(raw)), atol=1e-10, rtol=0)
            or not np.array_equal(t, inv[:, 0])
            or not np.array_equal(raw[:, 1], np.asarray(req["modes"])[phases])):
        raise ValueError(f"{name}: source clock or contact schedule mismatch")
    start, end = [round(motion[k] / DT) for k in ("start_s", "end_s")]
    ix = np.arange(start, end + 1, STEP, dtype=np.int64)
    if (ix[-1] != end or frames.shape != (len(ix), 28) or motion["frames"] != len(ix)
            or (any(entry["command"]) and (start != 0 or end != len(raw) - 1))):
        raise ValueError(f"{name}: unequal AMP and source intervals")
    selected = raw[ix]
    q, v = selected[:, 2:16], selected[:, 16:30]
    pos, vel = q[:, 6:][:, order], v[:, 6:][:, order]
    if (not np.allclose(pos - header["NominalJointPositions"], frames[:, 6:14], atol=1e-12, rtol=0)
            or not np.array_equal(vel, frames[:, 14:22])):
        raise ValueError(f"{name}: original joint samples disagree with AMP")
    states = solver.evaluate(q, v)
    mode = selected[:, 1].astype(np.int64)
    forces = selected[:, 30:42].reshape(-1, 4, 3)
    states.update(time=np.arange(len(ix)) * header["FrameDuration"], source_time=t[ix], source_index=ix,
                  joint_pos=pos, joint_vel=vel, foot_contact=(mode[:, None] & [2, 1]) != 0,
                  foot_contact_force=forces[:, :2] + forces[:, 2:], joint_torque=inv[ix, 1:9],
                  inverse_dynamics_residual=inv[ix, 9:])
    if any(not np.isfinite(x).all() for x in states.values()):
        raise ValueError(f"{name}: non-finite export")
    # Keep discriminator-only layout and heading labels out of the world-frame schema.
    header.pop("FrameLayout")
    header.update(FormatVersion="lw_rsi_v1", WorldFrame="Z-up", RootVelocityFrame="world",
                  QuaternionOrder="wxyz", RotationConvention="link_to_world",
                  SourceAMPFile=name, SourceAMPSHA256=amp_sha, SourceRelease=RELEASE,
                  SourceURDF="solver_provenance/LW.urdf", SourceURDFSHA256=URDF,
                  SourceDenseSHA256=files["dense.csv"], SourceFrameDuration=DT,
                  FootContactSource="OCS2 modeSchedule, left=2 right=1",
                  JointTorqueSource="inverse_dynamics.csv, RNEA estimate minus J^T f")
    out = motions / Path(name).with_suffix(".npz").name
    np.savez_compressed(out, **header, **states)
    return dict(file=f"motion_rsi/{out.name}", sha256=sha(out), amp_file=name, amp_sha256=amp_sha,
                command=entry["command"], frames=len(ix), raw_directory=f"rollouts/{directory.name}",
                source_sha256=files, raw_rows=len(raw), first_index=start, last_index=end,
                task_sha256=entry["task_sha256"], solver_sha256=entry["rollout_backend_sha256"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, type=Path, help="Generation root with rollouts and solver_provenance")
    parser.add_argument("--assets", type=Path, default=None,
                        help="Foot 2.0 assets directory, used only for the two pinned STL files")
    parser.add_argument("--output", type=Path, help="New sibling directory, must not exist")
    args = parser.parse_args()
    if args.assets is None:
        args.assets = args.source / "solver_provenance/foot2"
    source = args.source.resolve()
    dest = (args.output or source.with_name(RELEASE + "_rsi_v1")).resolve()
    if dest.exists() or source in dest.parents:
        parser.error("Use a fresh output directory outside the source library")
    hashes = published_hashes(source)
    report = json.loads(checked(source / "report.json", REPORT))
    solver = SolverModel(source / "solver_provenance/LW.urdf", args.assets / "meshes")
    entries = []
    with tempfile.TemporaryDirectory(dir=dest.parent, prefix=".lw-rsi-") as tmp:
        staging = Path(tmp) / dest.name
        motions = staging / "motion_rsi"
        motions.mkdir(parents=True)
        for episode in report["episodes"]:
            name = episode["motion"]["file"]
            entries.append(export_clip(source, motions, solver, episode, hashes[name]))
            if len(entries) % 25 == 0:
                print(f"Exported {len(entries)} / {len(hashes)}", flush=True)
        total = sum(e["frames"] for e in entries)
        if (len(hashes) != 153 or total != 109353 or {e["amp_file"] for e in entries} != set(hashes)
                or hashes != published_hashes(source) or sha(source / "solver_provenance/LW.urdf") != URDF):
            raise ValueError("Source files changed or release inventory mismatch")
        manifest = dict(format_version="lw_rsi_v1", source_release=RELEASE, source_sha256sums=CHECKSUM,
                        report_sha256=REPORT, source_urdf="solver_provenance/LW.urdf", urdf_sha256=URDF,
                        mesh_sha256=MESHES, source_dt=DT, sample_stride=STEP, frame_duration=STEP * DT,
                        clips=len(entries), frames=total, joint_names=report["joint_order"], foot_names=FEET,
                        force_point_names=POINTS, export_script_sha256=sha(Path(__file__)),
                        versions=dict(pinocchio=pin.__version__, numpy=np.__version__, scipy=scipy.__version__),
                        trajectories=entries)
        (staging / "manifest.json").write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n")
        staging.rename(dest)
    print(f"Exported {len(entries)} clips, {total} frames to {dest}")


if __name__ == "__main__":
    main()
