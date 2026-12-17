set -eo pipefail
d=$(realpath "${1:?new, empty existing output directory}")
o=$d
cp "$(dirname "$0")/rooms.py" "$d/rooms.py"
python3 "$d/rooms.py" "$d/rooms"
for k in J K L; do
  case "$k" in
    J) seed=29001; sigma=.004; room=5;;
    K) seed=85433; sigma=.009; room=7;;
    L) seed=66351; sigma=.012; room=6;;
  esac
  sed -e "s/76619/$seed/" -e "s/,\.007,len/,$sigma,len/" -e "/vx.append((-4,-6,6))/,/sign\*2,54/s/\b6\b/$room/g" "$o/rooms.py" > "$o/rooms$k.py"
  python3 "$o/rooms$k.py" "$d/rooms$k"
  sha256sum "$d/rooms$k/rooms${k}_0.db3" >> "$d/held.sha256"
done
