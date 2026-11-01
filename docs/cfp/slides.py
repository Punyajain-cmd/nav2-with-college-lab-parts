import json, os
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import FancyBboxPatch
import os; R=os.path.join(os.path.dirname(os.path.abspath(__file__)),"..",".."); PL=os.path.join(R,"experiments","plots")+"/"; SM=json.load(open(os.path.join(R,"experiments","results","summary.json")))
LAT=SM.get("serial_rtt_emulator",{})
G="#0a5235"; S="#fada8a"; D="#222"
def page(n,title):
    f=plt.figure(figsize=(13.333,7.5)); a=f.add_axes([0,0,1,1]); a.set_xlim(0,16); a.set_ylim(0,9); a.axis("off")
    a.add_patch(plt.Rectangle((0,7.9),16,1.1,color=G)); a.text(0.5,8.45,title,color="white",fontsize=26,weight="bold",va="center")
    a.text(15.5,0.3,f"ROSCon India 2026  ·  {n}/5",ha="right",fontsize=11,color="#666"); return f,a
def bullets(a,items,x=0.6,y=7.3,fs=17,dy=0.62):
    for t in items:
        a.text(x,y,"•  "+t,fontsize=fs,color=D,va="top",wrap=True); y-=dy
def box(a,x,y,w,h,t,c="#e8f3ee",fs=13):
    a.add_patch(FancyBboxPatch((x,y),w,h,boxstyle="round,pad=0.05",fc=c,ec=G,lw=2)); a.text(x+w/2,y+h/2,t,ha="center",va="center",fontsize=fs,color=D)
def arrow(a,x1,y1,x2,y2,t=""):
    a.annotate("",(x2,y2),(x1,y1),arrowprops=dict(arrowstyle="<->",lw=2,color=G))
    if t: a.text((x1+x2)/2,(y1+y2)/2+0.25,t,ha="center",fontsize=11,color=G)
def img(f,x,y,w,h,name):
    ax=f.add_axes([x/16,y/9,w/16,h/9]); ax.imshow(plt.imread(PL+name)); ax.axis("off")
def pend(a,x,y,w,h,t):
    a.add_patch(plt.Rectangle((x,y),w,h,fc="#f6f6f6",ec="#999",ls="--",lw=2))
    a.text(x+w/2,y+h/2,t+"\n[ REAL ROBOT: PENDING ]",ha="center",va="center",fontsize=12,color="#777")
def tbm(a,x,y,w,h,t):
    a.add_patch(plt.Rectangle((x,y),w,h,fc="#f6f6f6",ec="#999",ls="--",lw=2))
    a.text(x+w/2,y+h/2,t+"\n\n[ TO BE MEASURED ]",ha="center",va="center",fontsize=13,color="#777")
with PdfPages("roscon_slides.pdf") as pdf:
    f,a=page(1,"Nav2 on College-Lab Parts: What Breaks, What Lies")
    a.text(0.6,7.2,"Arduino Uno · L298N · HC-SR04 · 20-slot encoders · laptop  =  ₹0 new hardware",fontsize=17,color=G,va="top")
    bullets(a,["These parts are already in most Indian college labs (Robocon, e-Yantra, Inter-IIT teams)",
               "Nav2 tutorials assume a lidar, quadrature encoders and an SBC",
               "We ran ros2_control + EKF + Nav2 on these parts anyway, and measured everything",
               "Two failure stories with numbers, the fixes, then sim vs real",
               "You leave with: an open repo, a bring-up checklist and a BOM"],y=6.3,fs=16)
    box(a,10.6,1.2,4.8,2.6,"[ photo of the robot ]",c="#fff",fs=14)
    a.text(0.6,0.9,"Punya Malaiya Jain · IIT Madras",fontsize=14,color="#444")
    pdf.savefig(f); plt.close(f)

    f,a=page(2,"Architecture: Same Launch Files, Sim or Real")
    box(a,0.6,3.2,3.8,3.6,"Arduino Uno\n\nPWM → L298N\nslot-count ISRs\nHC-SR04 ping\nwatchdog (stop)")
    box(a,6.0,3.2,4.4,3.6,"Laptop: ros2_control\nUnoSystem (C++)\n(serial, 115200, 50 Hz)\n\ndiff_drive_controller\nrange_sensor_broadcaster")
    box(a,11.8,3.2,3.8,3.6,"robot_localization EKF\n(+ optional gyro)\nNav2: navfn + RPP,\nrange costmap layer")
    arrow(a,4.5,5.0,5.9,5.0,"USB serial"); arrow(a,10.5,5.0,11.7,5.0,"topics")
    box(a,6.0,0.9,4.4,1.6,"Gazebo twin via a pty Uno EMULATOR:\nsame plugin, YAML, launch",c="#fff6dc")
    a.annotate("",(8.2,3.1),(8.2,2.6),arrowprops=dict(arrowstyle="<->",lw=2,ls="--",color=G))
    a.text(0.6,2.2,"Protocol:\n  PC→MCU: 'V,<seq>,<pwmL>,<pwmR>\\n'\n  MCU→PC: 'E,<seq>,<tL>,<tR>,<us_mm>,<ms>\\n'\n  300 ms watchdog",fontsize=12,family="monospace",va="top")
    pdf.savefig(f); plt.close(f)

    f,a=page(3,"Failure 1: Encoders That Can't Tell Forward from Reverse")
    bullets(a,["20 slots → π·d/20 of travel per tick: very coarse",
               "No direction: infer the sign from the last commanded PWM",
               "Failure cases: coasting, reversing, pushes, wheel slip",
               "Old rule (fixed dead-time): sometimes 90° heading errors",
               "Fix: wheel sign from a motor-lag model\nof the PWM, + EKF, big odom covariance"],fs=15,dy=0.75)
    img(f,8.6,1.0,7.2,6.6,"umbmark.png")
    u=lambda c: SM["umbmark_"+c]["emax_m"]
    a.text(0.6,2.4,f"SIM UMBmark median odom err (m): ideal {SM['umbmark_ideal']['odom_err_median_m']:.3f}\n  naive {SM['umbmark_naive']['odom_err_median_m']:.2f} · fix v2+EKF {SM['umbmark_inferred']['odom_err_median_m']:.2f} (n={SM['umbmark_inferred']['n']} each)\nReal-robot UMBmark: PENDING",fontsize=12,color=G,va="top")
    pdf.savefig(f); plt.close(f)

    f,a=page(4,"Failure 2: Nav2 Says SUCCEEDED, EKF Drifts 41 m")
    nv=lambda c: SM["nav_"+c]
    bullets(a,[f"SIM, 20 goals each: ideal {nv('ideal')['success']}/20 · direction-less {nv('naive')['success']}/20 · fix {nv('inferred')['success']}/20 (true err < 0.25 m)",
               f"Nav2 reported SUCCEEDED for {nv('inferred')['nav2_reported_success']}/20 with the fix: it checks its OWN pose",
               "  → always score against ground truth",
               "23.5 m 'EKF divergence' = the odometry source stalled, while",
               "  robot_localization kept going at the last velocity: reproduced 13 m and 41 m",
               "  → watch odom gaps; one ROS_DOMAIN_ID per experiment"],fs=14,dy=0.62,x=0.4)
    img(f,7.6,0.4,8.2,3.6,"nav_trials.png")
    pend(a,0.4,0.6,6.8,1.6,"Same 20-goal protocol on the real robot")
    pdf.savefig(f); plt.close(f)

    f,a=page(5,"Sim vs Real, and What You Can Use on Monday")
    bullets(a,["Measured in sim: UMBmark drift, goal success, time-to-goal, serial RTT ("+(f"{LAT.get('p50_ms')} ms p50" if LAT else "n/a")+")",
               "Sim has no wheel slip: real numbers will be worse. Real-robot runs: PENDING",
               "Repo: firmware, ros2_control plugin, Uno emulator, Gazebo twin, Nav2/EKF configs, test scripts",
               "Bring-up checklist: emulator first → sim → real, with the same launch file",
               "Lessons: test against an emulator · score with ground truth · watch the odom stream",
               "Cost: ₹0 new hardware (optional: MPU6050, phone camera)"],fs=15,dy=0.85)
    box(a,11.6,0.9,3.8,1.5,"[ QR code: GitHub repo ]",c="#fff",fs=13)
    pdf.savefig(f); plt.close(f)
