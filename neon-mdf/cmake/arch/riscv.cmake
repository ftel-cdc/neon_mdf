# RISC-V compiler/linker architecture flags seam.
function(neon_mdf_apply_riscv_arch target march mabi)
  set(_arch_flags -march=${march} -mabi=${mabi})
  target_compile_options(${target} PUBLIC ${_arch_flags})
  target_link_options(${target} PUBLIC ${_arch_flags})
endfunction()
