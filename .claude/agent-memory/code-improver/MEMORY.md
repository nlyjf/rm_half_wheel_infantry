# Project Patterns & Conventions

## Object-Oriented C (OOP) Refactoring
- **Encapsulation**: Many application files (like `chassis.c`) default to using extensive file-scoped `static` variables. Always suggest refactoring these into a unified `XXXInstance_s` structure.
- **Initialization**: Initialization functions often hardcode parameters and use `void Init()`. Flag these and enforce the `XXXInstance* XXXRegister(XXX_Init_Config_s* conf)` unified signature as per `CLAUDE.md`.

## Application Layer Decoupling
- **Direct Coupling Violations**: Applications sometimes directly initialize or access other applications (e.g., `ChassisInit()` calling `UITaskInit()` to get a pointer to referee data). This violates the strict Pub-Sub requirement.
- **Pub-Sub Enforcement**: Ensure that inter-application communication is strictly handled via `SubRegister`/`PubRegister` (for `ONE_BOARD`) or `CANComm` (for multi-board), preventing direct cross-application function calls.