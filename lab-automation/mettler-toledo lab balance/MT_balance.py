import serial
import datetime
import numpy as np
from queue import Queue

class MT_balance():
    def __init__(self,COM_port):
        
        self.port = serial.Serial(
            port=COM_port,
            baudrate=9600,
            parity=serial.PARITY_NONE,
            bytesize=serial.EIGHTBITS,
            stopbits=serial.STOPBITS_ONE,
            timeout=1
            )

    def get_measurement(self):
        line = ""
        while len(line)<26:
            line = bal.port.readline().decode()
        line = line.replace(" ","")
        line = line.replace("\n","")
        line = line.replace("\r","")
        line = line.replace("g","")
        line = line.replace("D","")
        return float(line)

class MasterFlex():
    
    # Control Codes
    STX = '\x02'.encode()
    ACK = '\x06'.encode()    
    ENQ = '\x05'.encode()
    CR  = '\x0D'.encode()

    tubing = {"L/S 13":0.36/6,
              "L/S 14":1.3/6,
              "L/S 16":4.8/6,
              "L/S 25":10/6,
              "L/S 17":17/6,
              "L/S 18":23/6}
    
    def __init__(self,port,satnum="P01"):
        self.pump = serial.Serial(port=port,
                                  baudrate=4800,
                                  bytesize=serial.SEVENBITS,
                                  stopbits=serial.STOPBITS_ONE,
                                  parity=serial.PARITY_ODD,
                                  timeout=1)
        
        self.satnum = satnum.encode()
        setup_string = MasterFlex.STX + self.satnum + MasterFlex.CR
        
        self.pump.write(MasterFlex.ENQ)
        
        self.pump.reset_input_buffer()
        self.pump.write(setup_string)
    
    def raw_command(self,string=""):
        cmd_str = self.satnum + string.encode()
        self.pump.write(MasterFlex.STX + cmd_str + MasterFlex.CR)
        
    def halt(self):
        self.reset_input_buffer()
        self.raw_command("H")
        self.raw_command("Z")
    
    def command(self,rpm,rot):
        self.pump.reset_input_buffer()
        self.raw_command(f"S-{rpm:.1f}V{rot:.2f}G")

to_min = np.vectorize(lambda x : x.total_seconds()/60)


if __name__ == "__main__":
    
    filename = input("Save file name: ")
    end_mass = float(input("Target Mass (g): "))
    flowrate = float(input("Target Flowrate (g/min): "))
    correction = input("Correction Factor: ")
    
    bal = MT_balance("COM5")
    pump = MasterFlex("COM4")
    
    tubing = "L/S 14"
    vpr = correction*pump.tubing[tubing]
    rpm = flowrate/vpr
    
    with open(filename,"w") as f:
        f.write("Datetime,Mass(g)\n")
    
    time_list = Queue(maxsize=10)
    mass_list = Queue(maxsize=10)

    running = True
    initial_mass = bal.get_measurement()

    slopes = []

    pump.raw_command(f"S-{rpm:.1f}G0")
        
    while running:
        mass = bal.get_measurement()

        time_list.put(datetime.datetime.now())
        mass_list.put(mass)

        with open(filename,"a") as f:
            datestr = datetime.datetime.now().strftime("%m/%d/%Y %H:%M:%S")
            f.write(f"{datestr},{mass:.2f}\n")
        
        print(f"{datestr}: {mass:.2f} g",end="")
        # estimating flowrate over past 10 points
        
        if len(time_list.queue)>9:
            t = to_min(np.array(time_list.queue))
            m = np.array(mass_list.queue)

            slope = np.polyfit(t,m,1)[0]
            slopes += [slope,]
            print(f"   {slope:.2f} g/s",end="")
        
        print("")

        if (initial_mass-mass) > end_mass:
            running = False
            
    print("Endpoint reached")
    pump.halt()
    avg_slope = np.mean(slopes)
    print(f" Target Flowrate = {flowrate:.2f} g/min")
    print(f"Average Flowrate = {avg_slope:.2f} g/min")
    print(f"Suggested Calibration = {avg_slope/flowrate:.3f}")
    
    input("End")
