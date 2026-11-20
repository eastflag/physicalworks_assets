"""vega_1p_suction_2f85.urdf 를 만든다: 왼팔 = 흡착 컵 도구, 오른팔 = Robotiq 2F-85 (LGES 셀의 로봇 구성).

  python make_suction_2f85.py        # 같은 폴더의 vega_1p_robotiq_2f85.urdf → vega_1p_suction_2f85.urdf

왼팔의 Robotiq 링크를 지우고 L_arm_l8 에 도구 링크를 고정한다. 치수는 실물 도구를 잰 것이 아니다 —
ik_demo 가 쓰는 두 숫자만 맞춘다: L_gripper_base = L_ee +z 0.0825 (로봇에 깔린 dexmate_urdf), 컵 끝 = L_gripper_base +z 0.150 (SUCTION_LENGTH_M).
  L_gripper_base  ik_demo 의 EE 프레임 (방향 = L_ee)
  L_cup_tip       컵 끝 (방향 = L_ee) — L_ee 에서 +z 0.2325
모양: 마운트 원통(지름 7 cm) + 봉(지름 2.4 cm) + 컵(지름 5.4 cm, 끝 3 cm). 충돌 형상도 같은 원통이다.
"""
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
BASE_Z, CUP_LEN = 0.0825, 0.150            # L_ee → L_gripper_base · L_gripper_base → 컵 끝
RPY = "0 0 -1.57079"                       # L_ee 와 같은 방향


def cyl(link, name, radius, z0, z1, rgba):
    for tag in ("visual", "collision"):
        e = ET.SubElement(link, tag, name=f"{name}_{tag}")
        ET.SubElement(e, "origin", xyz=f"0 0 {(z0 + z1) / 2:.4f}", rpy="0 0 0")
        ET.SubElement(ET.SubElement(e, "geometry"), "cylinder", radius=f"{radius}", length=f"{z1 - z0:.4f}")
        if tag == "visual":
            ET.SubElement(ET.SubElement(e, "material", name=f"suction_{rgba.replace(' ', '_')}"), "color", rgba=rgba)


def main():
    tree = ET.parse(HERE / "vega_1p_robotiq_2f85.urdf")
    root = tree.getroot()
    root.set("name", "vega_1p_suction_2f85")
    kids = {}
    for j in root.findall("joint"):
        kids.setdefault(j.find("parent").get("link"), []).append(j)
    drop, stack = set(), [j for j in kids.get("L_arm_l8", []) if j.find("child").get("link") != "L_ee"]
    while stack:                                                   # L_arm_l8 아래(L_ee 제외) = 왼손 Robotiq 전부
        j = stack.pop()
        drop.add(j)
        stack += kids.get(j.find("child").get("link"), [])
    links = {j.find("child").get("link") for j in drop}
    for e in list(root):
        if e in drop or (e.tag == "link" and e.get("name") in links):
            root.remove(e)
    tool = ET.SubElement(root, "link", name="L_suction_tool")
    inertial = ET.SubElement(tool, "inertial")
    ET.SubElement(inertial, "origin", xyz="0 0 0.08", rpy="0 0 0")
    ET.SubElement(inertial, "mass", value="0.6")
    ET.SubElement(inertial, "inertia", ixx="0.002", ixy="0", ixz="0", iyy="0.002", iyz="0", izz="0.0004")
    cyl(tool, "L_suction_mount", 0.035, 0.0, BASE_Z, "0.25 0.27 0.30 1")                               # 마운트
    cyl(tool, "L_suction_rod", 0.012, BASE_Z, BASE_Z + CUP_LEN - 0.03, "0.70 0.72 0.75 1")           # 봉
    cyl(tool, "L_suction_cup", 0.027, BASE_Z + CUP_LEN - 0.03, BASE_Z + CUP_LEN, "0.10 0.10 0.12 1")  # 컵
    j = ET.SubElement(root, "joint", name="L_suction_tool_j", type="fixed")
    ET.SubElement(j, "origin", xyz="0 0 0", rpy="0 0 0")
    ET.SubElement(j, "parent", link="L_arm_l8")
    ET.SubElement(j, "child", link="L_suction_tool")
    for name, z in (("L_gripper_base", BASE_Z), ("L_cup_tip", BASE_Z + CUP_LEN)):
        ET.SubElement(root, "link", name=name)
        j = ET.SubElement(root, "joint", name=f"{name}_j", type="fixed")
        ET.SubElement(j, "origin", xyz=f"0 0 {z}", rpy=RPY)
        ET.SubElement(j, "parent", link="L_arm_l8")
        ET.SubElement(j, "child", link=name)
    ET.indent(tree, "  ")
    out = HERE / "vega_1p_suction_2f85.urdf"
    tree.write(out, encoding="utf-8", xml_declaration=True)
    print(out, len(root.findall("link")), "links", len(root.findall("joint")), "joints", "· 지운 왼손 링크", len(links))


if __name__ == "__main__":
    main()
