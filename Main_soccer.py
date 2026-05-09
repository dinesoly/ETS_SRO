import time
import math
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

# Import class dari file robot_roles.py
from Settings_soccer import GoalkeeperRobot, KickerRobot, ParticipantRobot

def main():
    print("=" * 60)
    print("SIMULASI ROBOT SOCCER - INFINITE LOOP (BALL BOY RESET)")
    print("=" * 60)
    
    # 1. Koneksi API
    client = RemoteAPIClient()
    sim = client.require('sim')
    sim.setStepping(True)

    # 2. Inisialisasi Robot
    try:
        goalkeeper = GoalkeeperRobot(sim, 'Robot_Lawan_01', 'Gwang_Kuning', 'Bola_Merah')
        kicker = KickerRobot(sim, 'Robot_Pemain', 'Bola_Merah', 'Gwang_Kuning')
        participant = ParticipantRobot(sim, 'Robot_Lawan_02', 'Bola_Merah')
    except Exception as e:
        print(f"\n✗ Error inisialisasi robot: {e}")
        return

    # 3. Dapatkan Handle Environment
    try:
        goal_handle = sim.getObject('/Gwang_Kuning')
        ball_handle = sim.getObject('/Bola_Merah')
        ball_init_pos = sim.getObjectPosition(ball_handle, sim.handle_world)
        ball_start_z = ball_init_pos[2]
    except Exception as e:
        print(f"\n✗ Error mendapatkan handle lingkungan: {e}")
        return

    # 4. Mulai Simulasi
    sim.startSimulation()
    print("\nSimulasi dimulai! Tekan CTRL+C di terminal ini untuk berhenti.\n")
    print("-" * 60)

    try:
        is_resetting = False 

        while True:
            current_time = sim.getSimulationTime()
            ball_pos = sim.getObjectPosition(ball_handle, sim.handle_world)
            goal_pos = sim.getObjectPosition(goal_handle, sim.handle_world)
            robot3_pos = participant.get_position()
            
            dist_to_goal = math.hypot(ball_pos[0] - goal_pos[0], ball_pos[1] - goal_pos[1])
            dist_to_ballboy = math.hypot(ball_pos[0] - robot3_pos[0], ball_pos[1] - robot3_pos[1])
            
           
            if not is_resetting:
                if dist_to_goal < 1.0 or dist_to_ballboy < 0.45:
                    if dist_to_goal < 1.0:
                        print(f"\n[⚽] GOOOAAAL pada {current_time:.1f}s! ")
                    else:
                        print(f"\n[✋] Bola diamankan pada {current_time:.1f}s! ")
                    
                    is_resetting = True
                    kicker.state = "RETURN_HOME"
                    participant.mode = "RETREAT" 
                    sim.resetDynamicObject(ball_handle) 
            
            else:
                if kicker.state == "READY_TO_STRIKE":
                    sim.setObjectPosition(ball_handle, sim.handle_world, [0.0, 0.0, ball_start_z])
                    sim.resetDynamicObject(ball_handle)
                    
                    kicker.state = "APPROACH_BALL"
                    kicker.kick_executed = False 
                    is_resetting = False
                    time.sleep(0.5)


            if kicker.kick_executed and participant.mode in ["WAIT", "RETREAT"]:
                participant.mode = "CHASE"


            goalkeeper.step()
            kicker.step()
            participant.step()
            sim.step()
            
    except KeyboardInterrupt:
        print("\n\n" + "=" * 60)
        print("SIMULASI DIHENTIKAN OLEH USER")
        print("=" * 60)
        
    finally:
        # Cleanup
        try:
            sim.setStepping(False)
            sim.stopSimulation()
        except Exception:
            # Mengabaikan error ZMQ jika koneksi terputus paksa oleh CTRL+C
            pass
            
if __name__ == '__main__':
    main()