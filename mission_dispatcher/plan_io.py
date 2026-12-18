"""Plan loader shared by ROS and offline vision tests."""
from pathlib import Path
import yaml
from .models import Step, StepType


def load_mission_plan(path: str) -> tuple[str, str, list[Step]]:
    """读取并校验 mission YAML，返回 (mission 名称, 坐标系, 步骤列表)。

    YAML 结构见 missions/demo_3_steps.yaml。这里做严格校验而不是「尽量容错」：
    任务计划错一个字段，机器人可能跑到完全错误的位置，早失败比晚失败便宜。
    """
    mission_path = Path(path)
    with mission_path.open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream)

    if not isinstance(data, dict):
        raise ValueError("mission 文件顶层必须是 mapping（包含 name/frame_id/steps）")

    raw_steps = data.get("steps")
    if not isinstance(raw_steps, list) or not raw_steps:
        raise ValueError("mission 文件必须包含非空的 steps 列表")

    steps: list[Step] = []
    for index, raw in enumerate(raw_steps):
        if not isinstance(raw, dict):
            raise ValueError(f"第 {index} 个步骤必须是 mapping，收到 {type(raw).__name__}")

        raw_type = str(raw.get("type", "")).strip().upper()
        try:
            step_type = StepType(raw_type)
        except ValueError as exc:
            raise ValueError(
                f"第 {index} 个步骤的 type={raw.get('type')!r} 非法，"
                "只支持 NAVIGATE / WAIT"
            ) from exc

        try:
            step = Step(
                index=index,
                type=step_type,
                x=float(raw.get("x", 0.0)),
                y=float(raw.get("y", 0.0)),
                yaw=float(raw.get("yaw", 0.0)),
                seconds=float(raw.get("seconds", 0.0)),
                label=str(raw.get("label", "")),
            )
        except (TypeError, ValueError) as exc:
            raise ValueError(f"第 {index} 个步骤字段非法: {exc}") from exc
        steps.append(step)

    name = str(data.get("name") or mission_path.stem)
    frame_id = str(data.get("frame_id") or "map")
    return name, frame_id, steps
