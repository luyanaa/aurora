# Independent standard encoding data

The `*.opcodes` files in this directory (except `sxrv_custom.opcodes`) are unmodified
copies of extension tables from the RISC-V International `riscv-opcodes` repository:

- Repository: https://github.com/riscv/riscv-opcodes
- Commit: `a97ddb2afb310d34f681ef0e41845a4130b5decb`
- Source path: `extensions/<name>` for each `<name>.opcodes` file
- License: BSD-3-Clause, copied as `LICENSE.riscv-opcodes`
- Raw URL pattern:
  `https://raw.githubusercontent.com/riscv/riscv-opcodes/a97ddb2afb310d34f681ef0e41845a4130b5decb/extensions/<name>`
- `SHA256SUMS` records the exact bytes of every vendored file (the `rv_v.opcodes`
  hash is identical to `extensions/rv_v` at that commit).

Vendored extension set: the base/scalar ISA tables this project's toolchain can emit
(`rv_i`, `rv_m`, `rv_a`, `rv_f`, `rv_d`, `rv_c`, `rv_system`, `rv_zicsr`,
`rv_zifencei`, `rv_zfh`, `rv_zfhmin`, `rv_zba`, `rv_zbb`, `rv_zbc`, `rv_zbs`) plus
the standard vector extension and vector sub-extensions (`rv_v`, `rv_zvbb`,
`rv_zvbc`, `rv_zvfbfmin`, `rv_zvfbfwma`, `rv_zvkg`, `rv_zvkn`, `rv_zvkned`,
`rv_zvknha`, `rv_zvknhb`, `rv_zvks`, `rv_zvksed`, `rv_zvksh`). Pseudo/import lines
(`$pseudo_op`, `$import`) are skipped by the manifest generator; only real encodings
are entered in the manifest.

`sxrv_custom.opcodes` is the SX-RV custom-instruction list, using the same bit-token
syntax plus an expectation (`-> OP [FU]`) checking the RTL decoder for its mask/match.

Regenerating the manifest and generated conflict test:

```sh
python3 scripts/gen_encoding_manifest.py
```

The outputs are `reports/generated/encoding_manifest.json` and
`verif/tb_sxrv_encoding_manifest.sv`; `make enc-gen-check` verifies they are current
with the sources and `make sim-enc-manifest` runs the generated test.
