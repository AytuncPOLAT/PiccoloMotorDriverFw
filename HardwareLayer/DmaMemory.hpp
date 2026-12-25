#ifndef DMA_MEMORY_HPP
#define DMA_MEMORY_HPP

// Buffers accessed by DMA must use this attribute. The linker places them in
// D2 SRAM, which MPU_Config() maps as non-cacheable. The section is NOLOAD and
// is zeroed by main() before any peripheral is started.
#define DMA_BUFFER __attribute__((section(".dma_buffer"), aligned(32)))

#endif
