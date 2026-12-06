---
name: rm-f407-control-system
description: Maintain the DJI RoboMaster STM32F407 C-board firmware and its serial host tool, including Bootloader, seed, gimbal/chassis Service code, FreeRTOS, Board hardware boundaries and Device interfaces. Use for this repository's implementation, review and documentation.
---

# DJI C-board development specification

Read the applicable AGENTS.md first. Before changing code or architecture, read the root README, [Device and architecture principles](../../docs/development/Device与架构重构准则.md), [architecture and development rules](../../docs/README.md), and the affected module headers/source. For code/comment changes read [coding conventions](../../docs/development/coding_conventions.md); for wire changes read [protocols](../../docs/protocol/README.md) and shared/protocol; for delivery/Git work read [publication checks](../../docs/development/公开发布检查.md) and the local AGENTS.md publication agreement. Source and measured evidence determine implemented behavior. A handoff is a dated state/evidence index, not permission to resume old hardware or publication actions.

## Responsibilities

- All FreeRTOS APP projects retain and compile the complete Device source set. Unused devices stay uninitialized, with no task or UART binding; include capability without enabling it. Preserve per-assembly calibration/configuration values. Bootloader remains a separate minimal bare-metal project.
- Keep the seven C-board projects independent: Bootloader, neutral seed, Generic Omni Infantry gimbal and chassis, Folding Omni Infantry gimbal and chassis, and motor test. Hardware experiments use dedicated projects and startup entry points. New applications copy the seed; independent projects do not reference another project's User source.
- System owns initialization, static task resources/creation, lifecycle, timing and upgrade handoff. Service owns robot logic and each control cycle's explicit order. Host owns byte-frame/request/debug interfaces; concrete exports call the original parameter owner.
- Device owns its protocol, processing and result delivery. Board owns physical resources, vendor types/calls, complete transactions and hardware callbacks. Device/System/Host/Service must not include HAL or concrete GPIO/UART/SPI handles.
- Keep each small Service business in one C/H pair, including its dedicated defaults and algorithms. Group parameters, private state, internal calculations and public entry points; keep axis histories private to C. Do not split a business-only PID or small config into sibling modules. Independent input, motion, kinematics and peer communication remain separate businesses.
- Keep one responsibility's parameters, processing and result delivery together. Use subject-then-responsibility names. Do not add forwarding-only wrappers, generic registries, empty algorithms or tasks solely to move files.
- Board may own the sole CAN/UART TX tasks. Task loops stay with their actual module; all tasks are created directly and statically in system_startup. ISR work is bounded hardware service/copy/notification, not PID or protocol parsing.

## Data and controls

- Use private/local structures for internal work; use official length-one static queues for complete latest results and Peek for copied readers. DJI fixed-slot snapshots use short critical-section copies instead of per-motor queues; the Control task is their sole writer. Do not expose writable state or add custom Blackboard/meta wrappers.
- Keep original source timestamps. Reads do not renew age. Use task notifications for one fixed task and bounded FIFO for byte transactions. Preserve actual ownership, critical sections and DMA/CS ordering.
- CAN Board stores raw frames by bus/ID; Device or Service reads and decodes on its own cycle. DJI feedback may reparse the latest frame without renewing its timestamp. Maintain the sole TX owner and latest-value semantics.
- DJI uses dji_motor.c/.h and dji_motor_config.h in every APP. Fixed addresses use zero-based bus and group slot (0/1 for CAN1/CAN2 and 0..3 for ESC IDs 1..4). Init binds a slot; setters calculate immediately with measured dt; Submit applies the single configured power budget and packs both buses; its optional output returns the current power result directly. Chassis Service retains/publishes that result; Device has no global power-result cache or getter. Deinit exists only in motor_test; other APPs omit it, and Init still rejects occupied slots. No motor-pointer/group registration lists. Timeout/reset belongs only to UpdateFeedback; Stop clears targets/history/output but retains feedback and gains. Zero watts bypasses scaling. Use the public address API and copied results.
- Keep actual ID, direction, gear ratio, gains and motion limits in the corresponding Service configuration. Convert direction/gear ratio once at a defined boundary. Inertial yaw loops remain private to gimbal_control; encoder speed is not an equivalent inertial feedback source.
- Parameters, histories and targets each have one owner. A Host setter updates that owner; export code does not keep a second active value. Runtime parameter changes stay in RAM; persistent defaults are source changes.
- Retain finite/range/protocol/physical travel checks, motor offline zeroing and OTA maintenance inhibition. Do not add duplicate validity caches, unused recovery states or hidden back-calculation. Ki=0 produces no integral.
- Damiao 4310/4340 MIT, position-speed and speed capability lives in device/dm_motor. Each APP compiles the library. Service chooses the bus, slot, fixed mode and the ESC's actual PMAX/VMAX/TMAX. Service schedules submissions from its existing control cycle (project default 500 Hz); Submit attempts one frame per call. Board retains sole TX ownership. MIT gains act inside the ESC.
- BMI088 uses one gyro-triggered collection/fusion/publication task; raw chip-frame measurements remain available. GPIO pins belong to Board, LED/button behavior to Device, event interpretation to System.
- Computer, gimbal and chassis are peer robot controllers. Their messages belong to Service RobotLink, not a Device wrapper. RobotKinematics owns actual-angle conversion; RobotLink owns current message codecs and target delivery. Communication alone never takes motor control.

## Startup and memory

- CubeMX owns clocks, pins, DMA/NVIC and generated source; change .ioc before regenerating. Custom logic remains under User with minimal protected bridges.
- C-board Bootloader starts at 0x08000000 and occupies 48KB. APP starts at 0x08020000. The intervening 80KB is unused. Preserve the 32B UNINIT Boot Request at 0x2001FFE0 in both images.
- Compile with the project's ARM Compiler 5 configuration. Generate APP BIN from the Flash load region only; never include the RAM Boot Request region. A `.bin` has no embedded load address.
- Neutral seed does not create motion instances; gimbal/chassis keep their own bindings and seven/six custom tasks. Non-host business failure skips that functionality; base communication must remain usable where the existing startup contract permits.

## Host and collaboration

- Query the compiled variable catalog; preserve IDs, units, access, defaults and owner setters. Do not add arbitrary-address RAM access or a mirrored per-variable Python list.
- Preserve 0x41..0x43 and the current catalog protocol. Generic Omni Infantry Gimbal supports 0x48..0x4A single-value access. Other APPs provide 0x4B where implemented. Keep 0x47, 0x4C, 0x50 and 0x51 reserved. OTA waits for confirmed Bootloader readiness; telemetry STOP confirmation alone must not block the upgrade path.
- Keep the serial host core shared across C-board project adapters. Project runtime logs, captures and exported parameters stay separate and local.
- Refactoring preserves gains, units, directions, timing, protocol bytes and calculation order. Check the affected build/Map, actual public call sites and applicable local regression; identify untested hardware behavior explicitly.
- Preserve third-party licenses and generated markers. Do not commit credentials, personal paths, hardware serials, debugger sessions, captures or build artifacts. Use relative paths and local environment variables.
- Git publication, remote changes and hardware actions require explicit authorization. Prepare source-only delivery according to the documented scope; local test/verification tools are not part of the current delivery.

## Gimbal Service composition

- OperatorCommand alone interprets raw operator inputs and publishes one latest-command queue. Gimbal and chassis-command consumers Peek copies; do not scatter channel mapping into controllers or RobotLink.
- In Generic Omni Infantry, GimbalControl owns two-axis control, RobotKinematics actual feedback conversion, and ChassisCommand chassis velocity generation plus follow gains. RobotLink owns peer codecs and reception state; gimbal send/receive remain at cycle end. Chassis receives before ChassisControl, preserving same-cycle motion; its controller and Host copy commands/diagnostics through RobotLink getters, without a second active-command cache or an extra task/queue.
- Keep same-cycle intermediate results as copied structures. Do not add tasks, generic routers, per-business queues or empty shooting/input adapters solely for separation. Put parameters next to their actual owner and retain existing control behavior.

- Chassis Referee_Task owns normal USART6 referee parsing; RobotLink forwards six source-updated message classes to gimbal on CAN1 0x110..0x115. The shared contract is robot_link_referee.h. Gimbal exposes a private latest referee queue through GetRefereeData; it remains separate from the AutoAim target queue. Do not infer firing or power policy from communication.

## Video input and referee UI foundations

- VideoInput implements VT03/VT13 A9 53, 21B frames and latest raw-input delivery, not motion/UI mapping. Physical model remains unverified. Enable its task centrally only after selecting a 921600 8N1 Board port; never share one RX port with Referee.
- referee_link owns UART referee decoding/result publication and 0x0301 frame encoding/CRC. referee_graphics owns generic graphic/text/delete encoding and submission through Referee_SendInteraction; it does not own a screen scene. Chassis service/infantry_ui owns the scene, real data sources, sender/client identity and a shared 34ms submission interval. Its nonblocking Step runs at the existing control-cycle end; no UI task/queue or generic manager. Gimbal RobotLink sends actual joint/Pitch and interpreted mode on 0x101 at 100Hz; chassis copies through GetUiState. Unknown capacitor/friction values stay hidden; video shortcuts remain deferred. New upstream senders must share the total protocol budget.
- Board USART6 frame DMA copies one frame into immutable storage until hardware completion. It is separate from the UART1 host FIFO. Submit acceptance is not completion or client receipt. Keep one caller; hardware errors end/abort old DMA before buffer reuse. RX rearm aborts the old receive outside the critical section, then retains the existing protected cursor reset/rearm.

## Documentation and handoff

- Keep root README as the usage/architecture/startup/download entry, docs/README as the architecture/development index, and docs/protocol/README as the wire-format owner. Keep one canonical explanation per topic; link to it instead of copying it into multiple READMEs. Prefer one README per directory; keep a separate contract only when it has a real independent subject. Do not create historical reports inside source directories.
- Maintain current documents as the implemented present: replace stale names, defaults and paths, preserve meaningful units/constraints, and distinguish planned, implemented, offline-tested and hardware-tested work. New diagrams must match actual task order and data ownership; keep the root overview focused on architecture, startup/download, and runtime/task flow.
- Public documentation and comments contain repository-relative paths and engineering facts, not private development layouts, device addresses, personal judgments or chat attribution. Keep dated decisions, raw captures and handoffs in the configured private record area; preserve history there rather than appending migration stories to current code.
- For a handoff, record the actual workspace, dirty-tree/publication state, reading order, source entry points, verified image hashes/evidence, pending physical checks and deferred decisions. Clearly mark old scripts as reference, not instructions to rerun. Verify links and the existence of essential files. Do not regenerate or recompile unchanged firmware solely for a documentation handoff.

## Git and source-only delivery

- The local AGENTS.md owns project-specific publication destinations and workflow. A source edit does not authorize synchronizing a delivery tree, committing or pushing. When a separate delivery worktree exists, inspect its local diff before using the existing managed sync tool; do not overwrite a collaborator's edits or stage the entire dirty development tree.
- Deliver firmware/shared source, ioc, Keil projects/linker files, the serial host source and self-contained current rules. Include every local document referenced by the delivered Skill/rules. Preserve the portable VS Code files selected by the delivery policy; exclude local debugger state, builds, logs, captures, parameter experiments, private handoffs, test/verification scripts and ESP32 source from this delivery scope.
- Read repository-local commit name/email and configured fetch/push URLs before an authorized commit. Do not guess identity, change global Git settings or infer the login from the author name. Commit messages describe the concrete problem, final changes, validation and limitations; omit personal information and conversational attribution.
- Honor all destinations in the local publication agreement. Multiple push URLs are sequential, not atomic: verify each intended remote branch hash separately after an authorized push and report any partial failure. Do not force-push, rewrite history or change visibility as a side effect.
- Do not invent an open-source license; preserve third-party attribution. Source scans do not audit history or prove the absence of all secrets. A source-only checkout may omit local test tools: identify unavailable checks as NOT_RUN rather than fabricating results or reconstructing private tooling automatically.
