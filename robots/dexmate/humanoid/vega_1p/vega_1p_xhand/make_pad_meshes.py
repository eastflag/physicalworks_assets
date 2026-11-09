"""XHand1 의 검정 부분(실물 검정 고무·몸체)을 시각 메시에서 나눈다 — 원본 메시 하나를 <이름>_shell.obj(흰 커버)·<이름>_pad.obj(검정)로.

실물 배색(사용자 확인, 2026-11-09):
  손 베이스            손등 쪽 절반 흰색, 손바닥 쪽 절반 검정 — 옆에서 보면 옆날 절반이 경계
  엄지 중간 마디        손가락 안쪽만 검정, 커버는 흰색 (thumb_rota_link1)
  나머지 손가락 마디    손등 쪽 볼록 커버만 흰색, 옆판·안쪽은 검정 (엄지 끝 마디 포함)
'안쪽' = 손가락을 편 기본 자세에서 굽히는 쪽 = 관절 축(닫히는 쪽 = 한계 절댓값이 큰 쪽) × (관절 → 다음 관절 또는 메시 중심).
벌림 관절 링크(*_bend_link)·손 베이스는 손바닥 법선(손 베이스 왼 -y·오 +y). 면 방향은 OBJ 감김과 무관하게 |n·d| 로 본다.
5×3×3 mm 작은 부품(mesh_1_*)은 나누지 않는다. <collision> 은 원본 메시 그대로.
이미 나눈 URDF 에 다시 돌리면 먼저 원래 시각으로 되돌린 뒤 다시 나눈다 (기준을 바꿔 다시 실행해도 된다).
  physicalworks_teleop/venv/bin/python make_pad_meshes.py [DOR_T=0.3] [THR=0.5]
"""
import os
import re
import sys
import tempfile

import numpy as np
import pinocchio as pin

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
URDF = os.path.join(ROOT, "vega_1p_xhand.urdf")
MESH = "vega_1p_xhand/meshes"
DOR_T = float(sys.argv[1]) if len(sys.argv) > 1 else 0.3     # 커버 면 판정: 손등 쪽과 |n·d| 이상 평행
THR = float(sys.argv[2]) if len(sys.argv) > 2 else 0.5       # 엄지 중간 마디 안쪽 면 판정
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


def unsplit(text):
    """나눈 시각(shell + pad) → 원본 메시 시각 하나."""
    text = re.sub(r' *<visual name="[^"]*_pad">.*?</visual>\n', "", text, flags=re.S)
    return re.sub(r'<visual name="([^"]*)_shell">(.*?)_shell\.obj"', r'<visual name="\1">\2.obj"', text, flags=re.S)


def black_faces(m, d, g, i, o, V, F):
    link = o.name.rsplit("_", 1)[0]
    side = link.split("_")[0]
    Rg = g.oMg[i].rotation
    if link.endswith("base_link") or link.endswith("bend_link"):
        w = d.oMf[m.getFrameId(f"{side}_hand_base_link")].rotation @ np.array([0.0, -1.0 if side == "left" else 1.0, 0.0])
    else:
        j = o.parentJoint
        a = pin.getJointJacobian(m, d, j, pin.WORLD)[3:, m.joints[j].idx_v]           # 관절 축 (월드)
        iq = m.joints[j].idx_q
        a = a if abs(m.upperPositionLimit[iq]) >= abs(m.lowerPositionLimit[iq]) else -a
        kids = [k for k in range(1, m.njoints) if m.parents[k] == j]
        tip = d.oMi[kids[0]].translation if kids else Rg @ V.mean(0) + g.oMg[i].translation
        w = np.cross(a, tip - d.oMi[j].translation)
    dd = Rg.T @ (w / np.linalg.norm(w))                                                # 메시 좌표의 안쪽
    P = V[F]
    n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
    n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
    proj = V @ dd
    inner = P.mean(1) @ dd > 0.5 * (proj.min() + proj.max())                          # 안쪽(손바닥 쪽) 절반
    if link.endswith("base_link"):
        return inner
    if "thumb_rota_link1" in link:
        return inner & (np.abs(n @ dd) > THR)
    return ~(~inner & (np.abs(n @ dd) > DOR_T))


def main():
    text = unsplit(open(URDF).read())
    with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False) as t:                # 메시 경로를 절대 경로로 (임시 파일 위치와 무관)
        t.write(text.replace('filename="vega_1p_xhand/', f'filename="{ROOT}/vega_1p_xhand/').replace('filename="../', f'filename="{ROOT}/../'))
    m, _c, v = pin.buildModelsFromUrdf(t.name, package_dirs=[ROOT])
    os.remove(t.name)
    d, g = m.createData(), pin.GeometryData(v)
    q = pin.neutral(m)
    pin.framesForwardKinematics(m, d, q)
    pin.updateGeometryPlacements(m, d, v, g)
    pin.computeJointJacobians(m, d, q)
    done = set()
    for i, o in enumerate(v.geometryObjects):
        name = os.path.basename(o.meshPath)
        if not re.match(r"(left|right)_hand_", o.name) or name.startswith("mesh_1_") or name in done:
            continue
        done.add(name)                                          # 같은 메시를 쓰는 손가락들은 방향이 같다(평행)
        stem = name[:-4]
        V, F = load_obj(os.path.join(ROOT, MESH, name))
        blk = black_faces(m, d, g, i, o, V, F)
        save_obj(os.path.join(ROOT, MESH, f"{stem}_shell.obj"), V, F[~blk])
        save_obj(os.path.join(ROOT, MESH, f"{stem}_pad.obj"), V, F[blk])
        pat = re.compile(r'( *)<visual name="([^"]*)">(\s*<origin[^>]*/>)?(\s*<geometry>\s*)<mesh filename="' + re.escape(f"{MESH}/{name}") + r'"/>(\s*</geometry>\s*)</visual>\n')

        def two(mo):
            ind, vn, org, g0, g1 = mo.group(1), mo.group(2), mo.group(3) or "", mo.group(4), mo.group(5)
            return (f'{ind}<visual name="{vn}_shell">{org}{g0}<mesh filename="{MESH}/{stem}_shell.obj"/>{g1}</visual>\n'
                    f'{ind}<visual name="{vn}_pad">{org}{g0}<mesh filename="{MESH}/{stem}_pad.obj"/>{g1}'
                    f'<material name="xhand_pad"><color rgba="{PAD_RGBA}"/></material>\n{ind}</visual>\n')
        text, k = pat.subn(two, text)
        print(f"{name:14s} {o.name.rsplit('_', 1)[0]:28s} 면 {len(F):6d} → 검정 {int(blk.sum()):5d} ({blk.mean() * 100:4.1f}%) · 시각 {k}곳")
    open(URDF, "w").write(text)


if __name__ == "__main__":
    main()
