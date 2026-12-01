"""Run the board-maintenance MCP over local stdio."""

import asyncio
from typing import Any, Literal

from mcp.server.fastmcp import Context, FastMCP
from mcp.server.fastmcp.exceptions import ToolError
from mcp.types import ToolAnnotations
from pydantic import BaseModel, Field, StrictBool

import board
from safety_review import inspect_safety


mcp = FastMCP(
    "DAP_WL Board Maintenance",
    instructions=(
        "先运行 hardware_inventory，再使用 read_board_health 检查 SWD。"
        "GPIO 值是主控输出锁存器，实际动力电压需现场测量。"
        "烧录工具仅使用内置无动力诊断镜像，写入前需由用户通过客户端确认。"
    ),
)
ClockKHz = Literal[50, 100, 250, 500, 1000]
READ_ONLY = ToolAnnotations(readOnlyHint=True, openWorldHint=False)


class FlashConfirmation(BaseModel):
    physical_power_isolated_and_hl: StrictBool = Field(
        description="两路板载 XT30 和全部外接电机动力均已物理断开，机构停止，遥控在 HL。",
        default=False,
    )
    write_no_motion_diagnostic: StrictBool = Field(
        description="确认覆盖该芯片的首个 Flash 扇区，写入无动力诊断镜像。",
        default=False,
    )


async def run(function, *args):
    try:
        return await asyncio.to_thread(function, *args)
    except Exception as exc:
        raise ToolError(str(exc) or f"{type(exc).__name__}: 操作失败。") from exc


@mcp.tool(annotations=READ_ONLY, structured_output=True)
async def hardware_inventory() -> dict[str, Any]:
    """枚举本机调试探针与板载 STM32 USB-C。无需接入目标芯片。"""
    return await run(board.inventory)


@mcp.tool(annotations=READ_ONLY, structured_output=True)
async def read_board_health(
    probe_id: str | None = None, clock_khz: ClockKHz = 100,
) -> dict[str, Any]:
    """用 SWD attach 读取芯片身份、启动向量、复位标志与动力 GPIO。不复位、不暂停。"""
    return await run(board.inspect_board, probe_id, clock_khz)


@mcp.tool(annotations=READ_ONLY, structured_output=True)
async def read_diagnostic_usb(
    probe_id: str | None = None, clock_khz: ClockKHz = 100,
) -> dict[str, Any]:
    """仅在 SWD 镜像和 USB 芯片身份吻合时，查询诊断固件的 RC、CAN1 和 IMU。"""
    return await run(board.read_diagnostic_usb, probe_id, clock_khz)


@mcp.tool(annotations=READ_ONLY, structured_output=True)
async def review_firmware_safety() -> dict[str, Any]:
    """对当前源码检查动力默认状态、停机联锁、看门狗、接收缓冲与保护缺口。"""
    return await run(inspect_safety)


@mcp.tool(annotations=READ_ONLY, structured_output=True)
async def preview_diagnostic_flash(
    probe_id: str | None = None, clock_khz: ClockKHz = 100,
) -> dict[str, Any]:
    """预览固定诊断镜像、探针、芯片 UID 和受影响的 Flash 扇区。"""
    return await run(board.flash_plan, probe_id, clock_khz)


@mcp.tool(structured_output=True, annotations=ToolAnnotations(
    readOnlyHint=False, destructiveHint=True, idempotentHint=False, openWorldHint=False,
))
async def flash_no_motion_diagnostic(
    ctx: Context, probe_id: str | None = None, clock_khz: ClockKHz = 100,
) -> dict[str, Any]:
    """确认后备份并烧录内置无动力诊断固件，逐字节校验读回。"""
    plan = await run(board.flash_plan, probe_id, clock_khz)
    message = (
        f"探针 {plan['probe_id']}，芯片 UID {plan['chip_uid']}。"
        f"计划写入 {plan['firmware']}，首扇区 {plan['sector_start']}，128 KiB。"
        "请现场确认动力隔离及 HL，并确认允许写入。"
    )
    try:
        reply = await asyncio.wait_for(ctx.elicit(message=message, schema=FlashConfirmation), timeout=90)
    except Exception as exc:
        raise ToolError("客户端未完成现场确认。Flash 保持原状。") from exc
    if reply.action != "accept" or reply.data is None or not (
        reply.data.physical_power_isolated_and_hl and reply.data.write_no_motion_diagnostic
    ):
        return {"status": "not_confirmed", "flash_written": False}
    job = asyncio.create_task(run(board.program_confirmed, plan))
    try:
        return await asyncio.shield(job)
    except asyncio.CancelledError:
        # Do not interrupt an erase because the client stopped waiting.
        try:
            await asyncio.shield(job)
        except ToolError:
            pass
        raise


if __name__ == "__main__":
    mcp.run(transport="stdio")
