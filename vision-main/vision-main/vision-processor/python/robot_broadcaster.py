import socket
import json
import time

from visionsocket import VisionSocket

VISION_IP = '224.5.23.2'
VISION_PORT = 10006
OUT_IP = 'NETWORK IP TO SEND TO'
OUT_PORT = 5000

BLUE_TEAM_TRANSMIT = True
YELLOW_TEAM_TRANSMIT = True

class RobotBroadcaster(VisionSocket):
    def __init__(self, vision_ip, vision_port, out_ip, out_port):
        super().__init__(vision_ip, vision_port)
        self.out_ip = out_ip
        self.out_port = out_port
        
        # Setup UDP broadcast socket
        self.out_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.out_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

    def consume(self, wrapper):
        if not wrapper.HasField("detection"):
            return
            
        robots = []
        
        if YELLOW_TEAM_TRANSMIT:
        # Extract from yellow team
            for bot in wrapper.detection.robots_yellow:
                robots.append({
                    "team": "yellow",
                    "id": bot.robot_id,
                    "x": bot.x,
                    "y": bot.y,
                    "orientation": bot.orientation
                })
        
        if BLUE_TEAM_TRANSMIT:
        # Extract from blue team
            for bot in wrapper.detection.robots_blue:
                robots.append({
                    "team": "blue",
                    "id": bot.robot_id,
                    "x": bot.x,
                    "y": bot.y,
                    "orientation": bot.orientation
                })
            
        if robots:
            try:
                data = json.dumps(robots).encode('utf-8')
                self.out_sock.sendto(data, (self.out_ip, self.out_port))
            except Exception as e:
                print(f"Broadcast error: {e}")

if __name__ == '__main__':

    print(f"Listening on {VISION_IP}:{VISION_PORT}...")
    print(f"Broadcasting robot data (id, x, y, orientation) to {OUT_IP}:{OUT_PORT}...")

    with RobotBroadcaster(VISION_IP, VISION_PORT, OUT_IP, OUT_PORT):
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            print("\nStopping broadcast.")
