#!/bin/zsh
# Double-click to start the ground station and open it in the default browser.
cd "$(dirname "$0")" || exit 1
export PATH="/opt/homebrew/bin:/usr/local/bin:$PATH"
if curl -s -o /dev/null --max-time 2 http://127.0.0.1:8420/api/state; then open http://127.0.0.1:8420; exit 0; fi
command -v node >/dev/null || { echo "Node.js is not installed. Get it from nodejs.org, then try again."; read -r; exit 1; }
(sleep 1; open http://127.0.0.1:8420) &
exec node server/main.js
