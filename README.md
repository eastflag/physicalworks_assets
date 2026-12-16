# physicalworks_assets

PhysicalWorks 도구들(Teleop Task Studio · chomp_ik · Isaac Lab)이 **같이 쓰는 자산** 한 곳. 코드가 아니라 데이터 패키지다.

```
physicalworks_assets/            ← 저장소 루트 = 파이썬 패키지 (__init__.py)
  robots/<robot>.json            로봇 색인 (EE 구성별 URDF 참조·부위·EE 프레임·손 모델 위치)
  robots/dexmate/                Dexmate 것 = 파이썬 패키지 dexmate_urdf (humanoid/<모델>, hands/<손>). 결합 변형 URDF 도 humanoid/vega_1p 에
                                 robots/{humanoid,hands} 는 ../ 로 가는 심링크 — 원본 패키지 경로(dexmate_urdf/robots/humanoid/…)를 그대로 쓰는 코드 호환용
  robots/dexmate/usd/vega_1p/    Isaac USD (no·2f85_gripper·hook·mitten·xhand) — wheel 제외, 경로 참조만
  robots/robotera/hands/         XHand (xhand_2_25)
  robots/robotiq/hands/          Robotiq 2F-85 (단독 URDF·메시·USD)
  robots/lab/hands/              우리가 만든 것: mitten · hook · Robotiq 마운트 어댑터
  robots/lg/cloid/               LG CLOiD 몸체 URDF·메시 (cloid_description 사본, package:// → 상대경로)
  robots/unitree/g1/             Unitree G1 29 DOF: g1_29dof(원본)·g1_29dof_eg2(양손 EG2-4C2 외형)·g1_kin/g1_eg(Edge IK·충돌 상자)·충돌 쌍
  robots/inspire/hands/eg2_4c2/  Inspire EG2-4C2 그리퍼 메시 (CAD STL)
  objects/<id>/object.json       물체: 형상·파지점·비전 프롬프트 (+ mesh)
  scenes/<name>/scene.json       씬: 물체 배치 + 테이블 등 고정물
  isaac/<robot>/                 Isaac Sim/Lab USD 스테이지
```

## 참조 방법
- 파이썬: `from physicalworks_assets import path, load; load("scenes/watering/scene.json")`
- 문자열 참조(Teleop 어댑터 등): `pkg:physicalworks_assets:scenes/watering/scene.json`, 로봇은 `asset:robots/vega`
- 로봇 색인 안의 `urdf` 값은 `pkg:dexmate_urdf:<상대경로>` 다. `dexmate_urdf` 는 이 저장소의 `robots/dexmate` 가 같은 import 이름으로 설치된다(PyPI dexmate-urdf 는 설치하지 않는다 — 두 개가 있으면 먼저 잡히는 쪽이 쓰임).

## 규칙
- 저장소에 두는 메시는 파일당 몇 MB 이하. 큰 것은 릴리스 wheel 로 배포(GitLab 패키지 레지스트리) — git-lfs 는 쓰지 않는다(`pip install git+…` 쪽에 lfs 가 없으면 포인터만 설치됨).
- 물체 좌표: 물체 원점은 바닥 중심, z 위. 파지점(grasps)은 물체 기준 xyz(m)·rpy(deg) + 선택 `side`(left|right — Task Studio 가 고른 손에 맞는 파지점만 보여 준다)·`note`(사람용 설명).
- 씬 좌표: 로봇 base 기준 m. `object` 가 있으면 objects/ 의 물체 인스턴스, 없으면 inline 형상(shape/size).
- 씬 물체 선택 항목: `marks`(표면 자국: [{id, xy(물체 기준 m), r, color, on}] — Task Studio 🔴 토글, 시뮬에서 도구가 닿으며 지나가면 on=false), `fixed`(고정물), 상자의 `legs`(윗판 아래 다리 길이 m — 테이블), `random: {x: [lo, hi], y: [..], yaw: [..]}`(Task Studio 🎲 물체 다시 놓기 범위). 물체 `parts`(조합 도형: shape box|cylinder(r_top/r_bottom)|sphere, size, color, xyz, rpy, scale — 화분·스펀지) 또는 `mesh`(objects/<id>/ 기준 .obj/.glb) · 부품 `mesh`(parts 항목에 .obj — 토트 몸통 + 날개) · `mjcf`(objects/<id>/ 기준 MJCF: 맨 위 body 하나, 원점 = 바닥 중심. Task Studio 물리 시뮬이 이것의 충돌 조각·질량·힌지를 쓴다 — 없으면 mesh 의 볼록 껍질 하나로 부딪힘) (watering_can 메시는 CGTrader 구매 자산 — 조직 내부용).
- 새 로봇·손: 만든 주체(벤더) 폴더 아래에. 로봇 색인 `robots/<robot>.json` 에 참조 추가. 파일당 몇 MB 이하로.

## 설치
`pip install .`(wheel) 또는 개발용 심링크 두 개: `site-packages/physicalworks_assets → 이 폴더`, `site-packages/dexmate_urdf → 이 폴더/robots/dexmate`. 먼저 `pip uninstall dexmate-urdf`.

## 라이선스
랩이 만든 자산은 **MIT**(LICENSE). 벤더 구성요소는 각자의 라이선스 — NOTICE 와 licenses/ 참조(chomp_ik 와 같은 방식).
Dexmate 모델은 Apache-2.0 으로 상용 사용 가능. **Robotiq 2F-85 메시와 Robotera XHand 모델은 원 출처·라이선스가 아직 확인되지 않아
외부 배포 전에 확인이 필요하다**(내부 사용은 그대로). 확인되면 NOTICE 에 적고 전문을 licenses/ 에 넣는다.
