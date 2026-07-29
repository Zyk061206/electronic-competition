# CMSIS-DSP minimal RFFT subset

This directory contains the minimum source subset used by the 26G periodic
signal analyzer for a 4096-point floating-point real FFT.

Source:

`STM32FFTFilter-main/STM32FFTFilter-main/Lib/ARM_DSP`

The public `Include` tree is kept intact because the CMSIS-DSP headers refer to
one another. Only the required C sources are built:

- 4096-point fast real FFT and initialization
- 2048-point complex FFT and initialization
- radix-8 butterfly and bit reversal
- common twiddle/bit-reversal tables and constant FFT instances

The build uses `ARM_MATH_CM7` for STM32H743. The reference project used a CM4
definition, which must not be copied to this Cortex-M7 target.

CMSIS-DSP is licensed under Apache-2.0; see `LICENSE.txt`.
