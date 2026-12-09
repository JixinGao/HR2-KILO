#!/bin/bash
# Download HR2-KILO dataset bags (public Google Drive folder from README) into $1 (default ./data).
# Sizes: run.bag 370 MB, spin.bag 239 MB, short_corridor.bag 1.3 GB, long_corridor.bag 4.3 GB
D=${1:-./data}; mkdir -p $D; shift; SEQS=${@:-run spin}
declare -A ID=([run]=1hXwaKWFfJhtLN5WXMpNcp14yvmy-t4lg [spin]=1V9YzEZZy6UQkLdZ-N3SALhO_Zv0o29X7 \
  [short_corridor]=1JE2-tIr2FAxryt6z475KiHsulR_GDSRx [long_corridor]=1mTgwdm6NVuRE2aKnYhxo-yQiy6PcEIL6)
command -v gdown >/dev/null || pip install --user gdown
for s in $SEQS; do [ -f $D/$s.bag ] || gdown ${ID[$s]} -O $D/$s.bag; done
