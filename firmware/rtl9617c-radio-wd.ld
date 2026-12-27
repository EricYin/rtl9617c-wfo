ENTRY(pe_entry)
SECTIONS
{
    . = 0xbfc00000;
    .entry : { *(.entry) }
    ASSERT(. <= 0xbfc00180, "PE startup overlaps Taroko exception vector")
    . = 0xbfc00180;
    .exception_vector : { *(.exception_vector) }
    .entry_tail : { *(.entry_tail) }
    ASSERT(. <= 0xbfc00380, "PE helpers overlap exception handler")
    . = 0xbfc00380;
    .exception : { *(.exception) }
    . = 0xbfc00400;
    /* Keep only a bounded set of functions before the 0xbfc02000 mailbox so
     * compiler-outlined helpers across Clang versions never overlap it. */
    .text : {
        *(.text.main)
        *(.text.pe_rpq)
        *(.text.pe_rxq)
        *(.text.rx_work_recycle)
        *(.text.rx_buffer_recycle)
        *(.text.rx_reorder_ni_recycle)
        *(.text.rx_reorder_find)
        *(.text.rx_reorder_discard_stream)
        *(.text.rx_reorder_sync_stream)
        *(.text.rx_reorder_get_or_alloc)
        *(.text.rx_reorder_stream_valid)
        *(.text.rx_reorder_drain_contiguous)
        *(.text.rx_reorder_advance_to)
        *(.text.rx_reorder_flush_stream_all)
        *(.text.rx_reorder_flush_macid)
        *(.text.rx_reorder_skip_gap)
        *(.text.rx_completion_poll)
        *(.text.rx_status_poll)
        *(.text.rx_notify_done)
        *(.text.header_copy)
        *(.text.ni_mc_revoke)
        *(.text.pe_log_emit)
        *(.text.pe_log_mb_emit)
    }
    ASSERT(pe_main == 0xbfc00400, "PE entry trampoline must target pe_main")
    .rodata : { *(.rodata*) }
    .data : { *(.data*) }
    .bss : { *(.bss*) *(COMMON) }
    ASSERT(. <= 0xbfc02000, "PE code overlaps mailbox")
    . = 0xbfc02400;
    .rxq : { *(.rxq) *(.text*) }
    /* The -G0, -mno-abicalls, -fno-pic image has no GOT users. */
    /DISCARD/ : { *(.MIPS.abiflags) *(.reginfo) *(.pdr) *(.comment) *(.note*) *(.got) }
}
/* Code is loaded into the dedicated engine allocation. Per-radio request
 * rings use separate allocations; the existing IMEM window is 32KiB. */
ASSERT(. <= 0xbfc08000, "PE code exceeds instruction memory")
