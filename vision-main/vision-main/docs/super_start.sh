#!/bin/bash

# this runs the vision processor, geom publisher, graphical client
# note CURRENTLY vision processor & geom publisher are from tigers mannheim
#graphical client is legacy ssl-vision

# =====================================================
# Vision System Startup Script
#
# Usage:
#   1. Update the paths below for your machine.
#   2. Make executable: chmod +x start_vision.sh
#   3. Run: ./start_vision.sh
#   4. ctrl + c to free camera
# =====================================================

trap 'echo "Stopping services..."; kill $(jobs -p) 2>/dev/null; exit' SIGINT SIGTERM EXIT

# Update these paths
VISION_PROCESSOR_DIR="/path/to/vision-processor"
SSL_VISION_DIR="/path/to/ssl-vision"

echo "Starting Vision Processor..."
cd "$VISION_PROCESSOR_DIR" || exit
./build/vision_processor config.yml &

echo "Starting Geometry Publisher..."
python3 python/geom_publisher.py geometry-divC.yml &

echo "Starting SSL-Vision Graphical Client..."
cd "$SSL_VISION_DIR" || exit
./bin/graphicalClient &

echo "Starting Broadcaster script"
cd "$VISION_PROCESSOR_DIR" || exit
python3 python/robot_broadcaster.py &

echo "All services are running. Press Ctrl+C to stop."

wait