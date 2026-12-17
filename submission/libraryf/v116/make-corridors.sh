#!/usr/bin/env bash
set -eo pipefail
V=$(realpath "$(dirname "$0")/../v114")
d=$(realpath "$1")
test -d "$d"
test -z "$(ls -A "$d")"
python3 "$V/corridor.py" "$d/corridor"
for k in B C D E F G H I; do
  case "$k" in
    B) seed=96097; doors=4,13,21,32,45,57,66,77; inset=1.54; sigma=.012 ;;
    C) seed=35107; doors=6,11,19,24,30,39,49,55,62,71,76; inset=1.72; sigma=.010 ;;
    D) seed=48622; doors=5,10,18,28,40,47,51,60,64,73; inset=1.67; sigma=.009 ;;
    E) seed=19408; doors=4,12,21,27,35,44,52,63,72,79; inset=1.59; sigma=.006 ;;
    F) seed=92588; doors=7,17,23,35,46,58,71,76; inset=1.73; sigma=.012 ;;
    G) seed=78351; doors=2,15,19,24,33,46,53,64,70,75; inset=1.63; sigma=.011 ;;
    H) seed=35281; doors=4,14,25,32,48,55,67,77; inset=1.74; sigma=.008 ;;
    I) seed=6711; doors=3,8,17,28,38,51,58,66,74; inset=1.56; sigma=.014 ;;
  esac
  sed -e "s/76619/$seed/" -e "s/3,9,14,22,29,37,43,50,61,69,74,78/$doors/" \
     -e "s/\\.007,len(depth)/$sigma,len(depth)/" -e "s/1\\.61/$inset/g" "$V/corridor.py" > "$d/gen$k.py"
  python3 "$d/gen$k.py" "$d/blind$k"
  bag="$d/blind$k/blind${k}_0.db3"
  sha256sum "$bag" >> "$d/variants.sha256"
done
