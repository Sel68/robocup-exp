import socket
import json

LISTEN_IP = 'IP TO LISTEN TO'
LISTEN_PORT = 5000

def main():
    # Setup UDP socket
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((LISTEN_IP, LISTEN_PORT))
    
    print(f"Listening for robot data on {LISTEN_IP}:{LISTEN_PORT}...")
    
    try:
        while True:
            data, addr = sock.recvfrom(65536)
            try:
                # Decode JSON payloadcd
                robots = json.loads(data.decode('utf-8'))
                print(f"--- Received {len(robots)} robots from {addr} ---")
                for bot in robots:
                    print(f"  Team: {bot['team']}, ID: {bot['id']}, X: {bot['x']:.1f}, Y: {bot['y']:.1f}, Orientation: {bot.get('orientation', 0):.2f}")
            except json.JSONDecodeError:
                print(f"Received invalid JSON from {addr}: {data}")
    except KeyboardInterrupt:
        print("\nStopping listener.")

if __name__ == '__main__':
    main()
