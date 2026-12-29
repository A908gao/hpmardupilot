    .section .hpm_app_header, "a", @progbits
    .balign 4
    .globl hpm_app_header
hpm_app_header:
    .word 0x48504D41
    .word _start
    .word __fw_size__
    .word 0
