#!/bin/bash
# git_practice.sh - a first Git session on a tiny RD-2 project (Chapter 3, section 3.3).
# Usage: bash labs/ch03/git/git_practice.sh [folder]     (default: ~/git-practice)
# It prints every command before running it, so you can follow along and then
# type the same commands yourself. It commits as a fixed practice author at fixed
# dates, so your commit hashes match the book's; your own projects use your name:
#   git config --global user.name "Your Name"
#   git config --global user.email "you@example.com"
set -e
DIR=${1:-$HOME/git-practice}
export GIT_AUTHOR_NAME="RD-2 Student" GIT_AUTHOR_EMAIL="student@example.com"
export GIT_COMMITTER_NAME="$GIT_AUTHOR_NAME" GIT_COMMITTER_EMAIL="$GIT_AUTHOR_EMAIL"
export GIT_CONFIG_GLOBAL=/dev/null GIT_CONFIG_NOSYSTEM=1   # ignore signing and other settings
T=1767238200                  # so the first commit is 1 January 2026, 10:00 IST; then hourly
when() { T=$((T + 3600)); export GIT_AUTHOR_DATE="$T +0530" GIT_COMMITTER_DATE="$T +0530"; }
run() {                       # print the command (quoting arguments with spaces), then run it
  local out="$" a
  for a in "$@"; do [[ $a == *" "* ]] && out+=" \"$a\"" || out+=" $a"; done
  echo "$out"; "$@"; echo
}

rm -rf "$DIR"; mkdir -p "$DIR"; cd "$DIR"
run git init -q -b main rd2
cd rd2

# --- first snapshot: a README and the first parameter file ---
mkdir -p params
printf '# RD-2: 450 mm GPS quadcopter\nStudy project from the book.\n' > README.md
printf 'MOT_SPIN_ARM 0.10\n' > params/rd2.parm
run git status --short
run git add README.md params/rd2.parm
when; run git commit -q -m "Start RD-2 project: README and first parameters"

# --- a change: see the difference, then commit it ---
printf 'MOT_SPIN_ARM 0.12\n' > params/rd2.parm
run git diff
when; run git commit -q -am "Raise MOT_SPIN_ARM so motors visibly spin when armed (R11)"

# --- a branch to try an idea without touching main ---
run git switch -q -c geofence
printf 'FENCE_ENABLE 1\nFENCE_TYPE 3\nFENCE_ALT_MAX 120\nFENCE_RADIUS 500\n' >> params/rd2.parm
when; run git commit -q -am "Add geofence: 120 m ceiling, 500 m radius (R13)"

# --- meanwhile, main moves on ---
run git switch -q main
printf 'Requirements: see design/reference-drones.md\n' >> README.md
when; run git commit -q -am "README: point to the requirements"

# --- bring the tested branch back into main ---
when; run git merge -q --no-edit geofence
run git log --oneline --graph --all
