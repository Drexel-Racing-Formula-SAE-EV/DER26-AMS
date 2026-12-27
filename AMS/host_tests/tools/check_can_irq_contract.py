#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Verify CAN1 NVIC/handler coverage matches the enabled HAL notifications."""
from pathlib import Path
import re
import sys

ROOT = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[2]
canbus = "".join(path.read_text() for path in sorted((ROOT / "drivers/can").glob("canbus*.c")))
msp = (ROOT / "board/Core/Src/stm32f7xx_hal_msp.c").read_text()
it_c = (ROOT / "board/Core/Src/stm32f7xx_it.c").read_text()
it_h = (ROOT / "board/Core/Inc/stm32f7xx_it.h").read_text()
ioc_files = sorted((ROOT / "board").glob("*.ioc"))
if not ioc_files:
    raise SystemExit("FAIL no CubeMX .ioc found")
ioc_configs = {path.name: path.read_text() for path in ioc_files}
rtos = (ROOT / "board/Core/Inc/FreeRTOSConfig.h").read_text()

def priority_limit(name):
    match = re.search(rf"^#define\s+{name}\s+(\d+)\s*$", rtos, re.M)
    if not match:
        raise SystemExit(f"FAIL cannot resolve {name}")
    return int(match.group(1))

ceiling = priority_limit("configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY")
lowest = priority_limit("configLIBRARY_LOWEST_INTERRUPT_PRIORITY")
if not 0 < ceiling <= lowest < 16:
    raise SystemExit("FAIL invalid Cortex-M7 FreeRTOS IRQ limits")

required_notifications = [
    "CAN_IT_RX_FIFO0_MSG_PENDING",
    "CAN_IT_RX_FIFO0_OVERRUN",
    "CAN_IT_TX_MAILBOX_EMPTY",
    "CAN_IT_BUSOFF",
    "CAN_IT_ERROR",
]
for token in required_notifications:
    if token not in canbus:
        raise SystemExit(f"FAIL enabled CAN notification token missing: {token}")

# bxCAN routes the enabled classes above to RX0, TX, and SCE respectively.
required_vectors = ["CAN1_RX0", "CAN1_TX", "CAN1_SCE"]
for vector in required_vectors:
    irq = f"{vector}_IRQn"
    handler = f"{vector}_IRQHandler"
    priorities = re.findall(rf"HAL_NVIC_SetPriority\({irq},\s*(\d+),\s*(\d+)\);", msp)
    if len(priorities) != 1:
        raise SystemExit(f"FAIL expected exactly one priority assignment for {irq}")
    priority, subpriority = map(int, priorities[0])
    if not ceiling <= priority <= lowest or subpriority != 0:
        raise SystemExit(f"FAIL {irq} priority violates FreeRTOS ISR API contract")
    for name, ioc in ioc_configs.items():
        setting = re.search(rf"^NVIC\.{irq}=(.*)$", ioc, re.M)
        fields = setting.group(1).replace("\\:", ":").split(":") if setting else []
        if fields[:3] != ["true", str(priority), str(subpriority)]:
            raise SystemExit(f"FAIL {name}: {irq} enable/priority differs from generated HAL")
    if f"HAL_NVIC_EnableIRQ({irq});" not in msp:
        raise SystemExit(f"FAIL {irq} is not enabled in HAL_CAN_MspInit")
    if f"HAL_NVIC_DisableIRQ({irq});" not in msp:
        raise SystemExit(f"FAIL {irq} is not disabled in HAL_CAN_MspDeInit")
    if handler not in it_h:
        raise SystemExit(f"FAIL {handler} prototype missing")
    block = re.search(rf"void\s+{handler}\s*\(void\)\s*\{{(.*?)\n\}}", it_c, re.S)
    if not block or "canbus_irq_handler(&hcan1);" not in block.group(1):
        raise SystemExit(f"FAIL {handler} bypasses deferred CAN mailbox refill")

# RX1 is intentionally unused because no FIFO1 notification is activated.
if "HAL_CAN_IRQHandler(hcan);" not in canbus:
    raise SystemExit("FAIL CAN IRQ wrapper does not dispatch HAL callbacks")
# Shared error dispatch relies on BOFF as the sole enabled ERRI source.
for source in ("CAN_IT_ERROR_WARNING", "CAN_IT_ERROR_PASSIVE", "CAN_IT_LAST_ERROR_CODE"):
    if source in canbus:
        raise SystemExit(f"FAIL shared ERRI decoding must handle {source} before enabling it")
if "CAN_IT_RX_FIFO1" in canbus:
    raise SystemExit("FAIL FIFO1 notification introduced without extending IRQ contract")

print("PASS CAN1 RX0/TX/SCE interrupt coverage matches HAL and " + ", ".join(ioc_configs))
