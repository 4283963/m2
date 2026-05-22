#!/bin/bash
set -e

echo "============================================"
echo "  Warehouse Drone Path Planner"
echo "  Build Script"
echo "============================================"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="$SCRIPT_DIR/planner_engine/build"

echo ""
echo "[1/4] Cleaning build directory..."
rm -rf "$BUILD_DIR"
mkdir -p "$BUILD_DIR"

echo "[2/4] Building C++ Planner Engine..."
cd "$BUILD_DIR"
cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=ON
cmake --build . --parallel

echo ""
echo "[3/4] Installing Python dependencies..."
cd "$SCRIPT_DIR/ros_gateway"
if [ -f "requirements.txt" ]; then
    pip install -r requirements.txt || echo "Warning: pip install failed, continuing..."
fi

echo ""
echo "[4/4] Installing frontend dependencies..."
cd "$SCRIPT_DIR/web_dashboard"
if [ -f "package.json" ]; then
    npm install || echo "Warning: npm install failed, continuing..."
fi

echo ""
echo "============================================"
echo "  Build Complete!"
echo "============================================"
echo ""
echo "C++ Planner Engine:"
echo "  Binary: $BUILD_DIR/planner_demo"
echo "  Tests:  $BUILD_DIR/tests/test_planner"
echo ""
echo "Python Gateway:"
echo "  cd $SCRIPT_DIR/ros_gateway"
echo "  python -m gateway.main --demo"
echo ""
echo "Frontend Dashboard:"
echo "  cd $SCRIPT_DIR/web_dashboard"
echo "  npm run dev"
echo "============================================"
