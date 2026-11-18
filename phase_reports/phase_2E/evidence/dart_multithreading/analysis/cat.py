import re,sys,bisect
syms=[]
for l in open(sys.argv[1]):
    p=l.split(" ",2)
    if len(p)==3: syms.append((int(p[0],16),p[2].strip()))
syms.sort(); addrs=[a for a,_ in syms]
cats=[("LCP / constraint solve (per island)",r"odelcpsolver|BoxedLcp|solveConstrainedGroup|ConstrainedGroup::|VelocityChange|isSymmetric|Impulse|ConstrainedTerms|ArticulatedInertia|InvProjArtInertia|canSolve"),
("collision detection (ODE broadphase/narrowphase)",r"libode\.so|collision-ode|CollisionObject|collide|ignoresCollision|BitmaskContact|computePosr|AABB|Aabb"),
("contact constraint build",r"ContactConstraint|buildConstrainedGroups|updateConstraints|uniteSkeletons|compressPath|isReactive|getSkeleton"),
("allocator (libc)",r"libc\.so"),
("gz-sim ECS / systems / plugins",r"libgz-|gz-sim8-|ArduPilot|CameraZoom|libstdc"),
("kernel",r"kernel")]
sec=None; tot={}; order=[]
def flush():
    if sec:
        print("##",sec); [print(f"{v:6.1f}%  {k}") for k,v in sorted(tot.items(),key=lambda x:-x[1])]
for l in open(sys.argv[2]):
    if l.startswith("####"):
        flush(); sec=l[5:].strip(); tot={}; continue
    m=re.match(r"\s*([\d.]+)%\s+(\S+)\s+\[.\]\s+(.*)",l)
    if not m: continue
    p=float(m.group(1)); dso=m.group(2); s=m.group(3)
    if dso.startswith("libdart.so") and s.startswith("0x"):
        i=bisect.bisect_right(addrs,int(s,16))-1; s="~"+syms[i][1]
    key=dso+" "+s
    k=next((k for k,r in cats if re.search(r,key)),"other DART (dynamics, kinematics)" if "libdart" in dso else "other")
    tot[k]=tot.get(k,0)+p
flush()
