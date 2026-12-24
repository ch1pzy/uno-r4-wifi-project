set pagination off
set confirm off
target extended-remote :3333
monitor reset halt
load

# 1. Set hardware breakpoints on both test completion and fault traps
break onTestComplete
break HardFault_Handler
break Default_Handler

continue

# 2. Check if we stopped in a fault handler instead of onTestComplete
if $pc == &HardFault_Handler || $pc == &Default_Handler
  printf "\n[HIL CRASH] CPU trapped in fault handler!\n"

  # Read Cortex-M4 System Control Block (SCB) Fault Status Registers
  set $cfsr  = *(unsigned int*)0xE000ED28
  set $hfsr  = *(unsigned int*)0xE000ED2C
  set $mmfar = *(unsigned int*)0xE000ED34
  set $bfar  = *(unsigned int*)0xE000ED38
  printf "CFSR: 0x%08X | HFSR: 0x%08X | MMFAR: 0x%08X | BFAR: 0x%08X\n", $cfsr, $hfsr, $mmfar, $bfar

  # Determine active stack frame (Bit 2 of LR: 0 = MSP, 1 = PSP)
  if ($lr & 0x4) == 0
    set $sp_frame = $msp
  else
    set $sp_frame = $psp
  end

  # Extract stacked Return Address (LR at offset +20) and Faulting PC (offset +24)
  set $stacked_lr = *(unsigned int*)($sp_frame + 20)
  set $stacked_pc = *(unsigned int*)($sp_frame + 24)
  printf "Faulting PC: 0x%08X | Stacked LR: 0x%08X\n", $stacked_pc, $stacked_lr

  # Resolve exact source file and line number from ELF debug symbols
  printf "--- Fault Source Location ---\n"
  info line *$stacked_pc
  printf "--- Caller Source Location ---\n"
  info line *$stacked_lr

  backtrace
  quit 1
end

# 3. Normal verification if onTestComplete was reached
if g_hilResult.isSuccess != 1 || g_hilResult.errorCode != 0
  printf "[HIL FAIL] Assertion failed: isSuccess=%d, errorCode=%d\n", g_hilResult.isSuccess, g_hilResult.errorCode
  backtrace
  quit 1
end

printf "[HIL PASS] Target state verified.\n"
monitor reset run
quit 0
