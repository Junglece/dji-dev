---
name: rm-f407-control-system
description: Maintain the DJI RoboMaster STM32F407 C-board firmware and its serial host tool, including Bootloader, seed, gimbal/chassis Service code, FreeRTOS, Board hardware boundaries and Device interfaces. Use for this repository's implementation, review and documentation.
---

# DJI C-board development specification

Before implementation, read the root README, [architecture and development rules](../../docs/README.md), and the affected module headers/source. For wire changes also read [protocols](../../docs/protocol/README.md) and shared/protocol. Source and measured evidence determine implemented behavior.

## Responsibilities

- Keep the four C-board projects independent: Bootloader, neutral seed, gimbal and chassis. New applications copy the seed; independent projects do not reference another project's User source.
- System owns initialization, static task resources/creation, lifecycle, timing and upgrade handoff. Service owns robot logic and each control cycle's explicit order. Host owns byte-frame/request/debug interfaces; concrete exports call the original parameter owner.
- Device owns its protocol, processing and result delivery. Board owns physical resources, vendor types/calls, complete transactions and hardware callbacks. Device/System/Host/Service must not include HAL or concrete GPIO/UART/SPI handles.
- Keep one responsibility's parameters, processing and result delivery together. Use subject-then-responsibility names. Do not add forwarding-only wrappers, generic registries, empty algorithms or tasks solely to move files.
- Board may own the sole CAN/UART TX tasks. Task loops stay with their actual module; all tasks are created directly and statically in system_startup. ISR work is bounded hardware service/copy/notification, not PID or protocol parsing.

## Data and controls

- Use private/local structures for internal work; use official length-one static queues for complete latest results and Peek for copied readers. Do not expose writable state or add custom Blackboard/meta wrappers.
- Keep original source timestamps. Reads do not renew age. Use task notifications for one fixed task and bounded FIFO for byte transactions. Preserve actual ownership, critical sections and DMA/CS ordering.
- CAN Board stores raw frames by bus/ID; Device or Service reads and decodes on its own cycle. DJI feedback may reparse the latest frame without renewing its timestamp. Maintain the sole TX owner and latest-value semantics.
- DJI transport owns model protocol and complete feedback processing; control owns instances/requests/per-motor calculation; control_pid owns pure PID math; power owns model/scaling/publication; validate owns candidate validation. Use public APIs, not private members.
- Keep actual ID, direction, gear ratio, gains and motion limits in the corresponding Service configuration. Convert direction/gear ratio once at a defined boundary. Inertial yaw loops remain in GimbalControl/GimbalPid; encoder speed is not an equivalent inertial feedback source.
- Parameters, histories and targets each have one owner. A Host setter updates that owner; export code does not keep a second active value. Runtime parameter changes stay in RAM; persistent defaults are source changes.
- Retain finite/range/protocol/physical travel checks, motor offline zeroing and OTA maintenance inhibition. Do not add duplicate validity caches, unused recovery states or hidden back-calculation. Ki=0 produces no integral.
- BMI088 uses one gyro-triggered collection/fusion/publication task; raw chip-frame measurements remain available. GPIO pins belong to Board, LED/button behavior to Device, event interpretation to System.
- Computer, gimbal and chassis are peer robot controllers. Their messages belong to Service RobotLink, not a Device wrapper. RobotKinematics owns actual-angle conversion; RobotLink owns current message codecs and target delivery. Communication alone never takes motor control.

## Startup and memory

- CubeMX owns clocks, pins, DMA/NVIC and generated source; change .ioc before regenerating. Custom logic remains under User with minimal protected bridges.
- C-board Bootloader starts at 0x08000000 and occupies 48KB. APP starts at 0x08020000. The intervening 80KB is unused. Preserve the 32B UNINIT Boot Request at 0x2001FFE0 in both images.
- Compile with the project's ARM Compiler 5 configuration. Generate APP BIN from the Flash load region only; never include the RAM Boot Request region. A `.bin` has no embedded load address.
- Neutral seed does not create motion instances; gimbal/chassis keep their own bindings and seven/five custom tasks. Non-host business failure skips that functionality; base communication must remain usable where the existing startup contract permits.

## Host and collaboration

- Query the compiled variable catalog; preserve IDs, units, access, defaults and owner setters. Do not add arbitrary-address RAM access or a mirrored per-variable Python list.
- Preserve 0x41..0x43 and current catalog/stream protocols. C-board 0x47/0x50/0x51 are retired. OTA waits for confirmed Bootloader readiness; telemetry STOP confirmation alone must not block the upgrade path.
- Keep host core shared across C/A project adapters. Project runtime logs, captures and exported parameters stay separate and local. The spare A-board firmware uses its own memory and hardware contracts; C-board evidence does not certify it.
- Refactoring preserves gains, units, directions, timing, protocol bytes and calculation order. Check the affected build/Map, actual public call sites and applicable local regression; identify untested hardware behavior explicitly.
- Preserve third-party licenses and generated markers. Do not commit credentials, personal paths, hardware serials, debugger sessions, captures or build artifacts. Use relative paths and local environment variables.
- Git publication, remote changes and hardware actions require explicit authorization. Prepare source-only delivery according to the documented scope; local test/verification tools are not part of the current delivery.
