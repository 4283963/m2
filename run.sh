#!/bin/bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "Starting Warehouse Drone Path Planning System..."

echo "Starting Python Gateway (Demo Mode)..."
cd "$SCRIPT_DIR/ros_gateway"
python -m gateway.main --demo &
GATEWAY_PID=$!

sleep 2

echo "Starting Frontend Dashboard..."
cd "$SCRIPT_DIR/web_dashboard"
npm run dev &
FRONTEND_PID=$!

echo ""
echo "============================================"
echo "  System Started!"
echo "============================================"
echo "Gateway PID: $GATEWAY_PID"
echo "Frontend PID: $FRONTEND_PID"
echo ""
echo "Dashboard: http://localhost:3000"
echo "WebSocket: ws://localhost:8765"
echo ""
echo "Press Ctrl+C to stop all services"
echo "============================================"

trap "kill $GATEWAY_PID $FRONTEND_PID 2>/dev/null; exit" SIGINT SIGTERM

wait
