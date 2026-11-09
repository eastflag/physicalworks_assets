"""XHand 손바닥·손가락 안쪽 패드(실물 검정 고무)를 시각 메시에서 나눈다 — 원본 메시 하나를 <이름>_shell.obj(흰 몸체)·<이름>_pad.obj(검정)로.

패드 = 손가락을 편 기본 자세에서 손바닥 쪽 절반에 있고, 면 방향이 손바닥 법선(손 베이스 왼 -y·오 +y)과 THR 이상 평행한 면.
OBJ 감김 방향과 무관하게 |n·d| 로 본다. 5×3×3 mm 작은 부품(mesh_1_*)은 나누지 않는다.
URDF 는 그 <visual> 을 shell(재질 없음 = 뷰어 기본색) + pad(<material> 검정) 두 개로 바꾸고, <collision> 은 원본 메시 그대로 둔다.
이미 나눈 URDF 에 다시 돌리면 아무것도 바꾸지 않는다. 기준을 바꾸려면 URDF 를 되돌린 뒤 다시 실행.
  physicalworks_teleop/venv/bin/python make_pad_meshes.py [THR=0.5]
"""
import os
import re
import sys

import numpy as np
import pinocchio as pin

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(os.path.dirname(HERE), "vega_1p_xhand.urdf")
MESH = "vega_1p_xhand/meshes"
THR = float(sys.argv[1]) if len(sys.argv) > 1 else 0.5
PAD_RGBA = "0.1 0.1 0.1 1"


def load_obj(p):
    V, F = [], []
    for line in open(p):
        if line.startswith("v "):
            V.append([float(x) for x in line.split()[1:4]])
        elif line.startswith("f "):
            idx = [int(t.split("/")[0]) for t in line.split()[1:]]
            F += [[idx[0] - 1, idx[k] - 1, idx[k + 1] - 1] for k in range(1, len(idx) - 1)]
    return np.array(V), np.array(F)


def save_obj(p, V, F):
    used = np.unique(F)
    new = -np.ones(len(V), int)
    new[used] = np.arange(len(used))
    with open(p, "w") as f:
        f.write("# make_pad_meshes.py\n" + "".join(f"v {x:.8f} {y:.8f} {z:.8f}\n" for x, y, z in V[used])
                + "".join(f"f {a + 1} {b + 1} {c + 1}\n" for a, b, c in new[F]))


def pad_faces(V, F, d):
    P = V[F]
    n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
    ln = np.linalg.norm(n, axis=1)
    ok = ln > 0
    n[ok] /= ln[ok, None]
    proj = V @ d
    return ok & (P.mean(1) @ d > 0.5 * (proj.min() + proj.max())) & (np.abs(n @ d) > THR)


def palm_dirs():
    """메시 파일 → 그 메시 좌표의 손바닥 방향 (기본 자세 FK)."""
    m, _c, v = pin.buildModelsFromUrdf(URDF, package_dirs=[os.path.dirname(HERE)])
    d, g = m.createData(), pin.GeometryData(v)
    pin.framesForwardKinematics(m, d, pin.neutral(m))
    pin.updateGeometryPlacements(m, d, v, g)
    out = {}
    for i, o in enumerate(v.geometryObjects):
        name = os.path.basename(o.meshPath)
        if not re.match(r"(left|right)_hand_", o.name) or name.startswith("mesh_1_") or "adapter" in o.name:
            continue
        side = o.name.split("_", 1)[0]
        palm_w = d.oMf[m.getFrameId(f"{side}_hand_base_link")].rotation @ np.array([0.0, -1.0 if side == "left" else 1.0, 0.0])
        out.setdefault(name, g.oMg[i].rotation.T @ palm_w)      # 같은 메시를 쓰는 손가락들은 방향이 같다(평행)
    return out


def main():
    text = open(URDF).read()
    if "_shell.obj" in text:
        print("이미 나눔 — 바꾸지 않음")
        return
    for name, d in sorted(palm_dirs().items()):
        stem = name[:-4]
        V, F = load_obj(os.path.join(os.path.dirname(HERE), MESH, name))
        pad = pad_faces(V, F, d)
        save_obj(os.path.join(os.path.dirname(HERE), MESH, f"{stem}_shell.obj"), V, F[~pad])
        save_obj(os.path.join(os.path.dirname(HERE), MESH, f"{stem}_pad.obj"), V, F[pad])
        pat = re.compile(r'( *)<visual name="([^"]*)">(\s*<origin[^>]*/>)?(\s*<geometry>\s*)<mesh filename="' + re.escape(f"{MESH}/{name}") + r'"/>(\s*</geometry>\s*)</visual>\n')

        def two(mo):
            ind, vn, org, g0, g1 = mo.group(1), mo.group(2), mo.group(3) or "", mo.group(4), mo.group(5)
            return (f'{ind}<visual name="{vn}_shell">{org}{g0}<mesh filename="{MESH}/{stem}_shell.obj"/>{g1}</visual>\n'
                    f'{ind}<visual name="{vn}_pad">{org}{g0}<mesh filename="{MESH}/{stem}_pad.obj"/>{g1}'
                    f'<material name="xhand_pad"><color rgba="{PAD_RGBA}"/></material>\n{ind}</visual>\n')
        text, k = pat.subn(two, text)
        print(f"{name:14s} 면 {len(F):6d} → 패드 {int(pad.sum()):5d} ({pad.mean() * 100:4.1f}%) · 시각 {k}곳")
    open(URDF, "w").write(text)


if __name__ == "__main__":
    main()
