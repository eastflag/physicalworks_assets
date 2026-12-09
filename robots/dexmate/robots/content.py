from .paths import RobotModel, RobotType, URDFModel


class DexdGripperModel(RobotModel):
    @property
    def dexd_gripper(self) -> URDFModel:
        return URDFModel(self._type, self._name, "dexd_gripper")


class F5d6HandModel(RobotModel):
    @property
    def f5d6_left(self) -> URDFModel:
        return URDFModel(self._type, self._name, "f5d6_left")

    @property
    def f5d6_right(self) -> URDFModel:
        return URDFModel(self._type, self._name, "f5d6_right")


class DexsGripperModel(RobotModel):
    @property
    def dm_gripper(self) -> URDFModel:
        return URDFModel(self._type, self._name, "dm_gripper")


class Vega1pModel(RobotModel):
    @property
    def vega_1p_f5d6(self) -> URDFModel:
        return URDFModel(self._type, self._name, "vega_1p_f5d6")

    @property
    def vega_1p_gripper(self) -> URDFModel:
        return URDFModel(self._type, self._name, "vega_1p_gripper")

    @property
    def vega_1p(self) -> URDFModel:
        return URDFModel(self._type, self._name, "vega_1p")

    @property
    def vega_1p_xhand(self) -> URDFModel:  # PhysicalWorks variant (dex/urdf 결합 모델, 메시 이름 일반형)
        return URDFModel(self._type, self._name, "vega_1p_xhand")

    @property
    def vega_1p_koras(self) -> URDFModel:  # PhysicalWorks variant
        return URDFModel(self._type, self._name, "vega_1p_koras")

    @property
    def vega_1p_hook(self) -> URDFModel:  # PhysicalWorks variant
        return URDFModel(self._type, self._name, "vega_1p_hook")

    @property
    def vega_1p_mitten(self) -> URDFModel:  # PhysicalWorks variant
        return URDFModel(self._type, self._name, "vega_1p_mitten")

    @property
    def vega_1p_hook_v1(self) -> URDFModel:  # PhysicalWorks variant (lab print V10-5)
        return URDFModel(self._type, self._name, "vega_1p_hook_v1")

    @property
    def vega_1p_hook_v2(self) -> URDFModel:  # PhysicalWorks variant (lab print V10-5)
        return URDFModel(self._type, self._name, "vega_1p_hook_v2")

    @property
    def vega_1p_robotiq_2f85(self) -> URDFModel:  # PhysicalWorks variant
        return URDFModel(self._type, self._name, "vega_1p_robotiq_2f85")

    @property
    def vega_1p_robotiq_2f85_gripper_adapter(self) -> URDFModel:  # PhysicalWorks variant
        return URDFModel(self._type, self._name, "vega_1p_robotiq_2f85_gripper_adapter")


class Vega1uModel(RobotModel):
    @property
    def vega_1u(self) -> URDFModel:
        return URDFModel(self._type, self._name, "vega_1u")

    @property
    def vega_1u_gripper(self) -> URDFModel:
        return URDFModel(self._type, self._name, "vega_1u_gripper")

    @property
    def vega_1u_f5d6(self) -> URDFModel:
        return URDFModel(self._type, self._name, "vega_1u_f5d6")


class Vega1Model(RobotModel):
    @property
    def vega_1_f5d6(self) -> URDFModel:
        return URDFModel(self._type, self._name, "vega_1_f5d6")

    @property
    def vega(self) -> URDFModel:
        return URDFModel(self._type, self._name, "vega")

    @property
    def vega_1_gripper(self) -> URDFModel:
        return URDFModel(self._type, self._name, "vega_1_gripper")

    @property
    def vega_1(self) -> URDFModel:
        return URDFModel(self._type, self._name, "vega_1")


class HandsType(RobotType):
    @property
    def dexd_gripper(self) -> DexdGripperModel:
        return DexdGripperModel("hands", "dexd_gripper")

    @property
    def f5d6_hand(self) -> F5d6HandModel:
        return F5d6HandModel("hands", "f5d6_hand")

    @property
    def dexs_gripper(self) -> DexsGripperModel:
        return DexsGripperModel("hands", "dexs_gripper")


class HumanoidType(RobotType):
    @property
    def vega_1p(self) -> Vega1pModel:
        return Vega1pModel("humanoid", "vega_1p")

    @property
    def vega_1u(self) -> Vega1uModel:
        return Vega1uModel("humanoid", "vega_1u")

    @property
    def vega_1(self) -> Vega1Model:
        return Vega1Model("humanoid", "vega_1")


hands = HandsType("hands")
humanoid = HumanoidType("humanoid")


def get_all_robot_dirs() -> list[RobotModel]:
    return []
