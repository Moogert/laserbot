# Fusion 360 Non-Modal Script: Add Dresspack Clamps, 360mm Spring Retractor & 3D Umbilicals
# Run via Utilities -> Scripts and Add-Ins inside LaserBot_UR12e_Full_Workcell.f3d
# Uses pure TemporaryBRepManager cylinders/cones (zero PipeFeature modal dialogs!).

import adsk.core, adsk.fusion, math

def cm(mm): return float(mm) / 10.0
def pt(x, y, z): return adsk.core.Point3D.create(cm(x), cm(y), cm(z))
def lerp3(a, b, t): return (a[0]+(b[0]-a[0])*t, a[1]+(b[1]-a[1])*t, a[2]+(b[2]-a[2])*t)

def mat_mul(A, B):
    return [[sum(A[i][k]*B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]

def dh_mat(d, a, al, th):
    ct, st, ca, sa = math.cos(th), math.sin(th), math.cos(al), math.sin(al)
    return [[ct,-st*ca,st*sa,a*ct],[st,ct*ca,-ct*sa,a*st],[0,sa,ca,d],[0,0,0,1]]

def ur12e_fk_mm(q):
    d=[180.7,0,0,174.15,119.85,116.55]; a=[0,-612.7,-571.55,0,0,0]; al=[math.pi/2,0,0,math.pi/2,-math.pi/2,0]
    T=[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]; fs=[T]
    for i in range(6): T=mat_mul(T,dh_mat(d[i],a[i],al[i],q[i])); fs.append(T)
    return fs

def fpt(T, x=0.0, y=0.0, z=0.0):
    return (T[0][0]*x+T[0][1]*y+T[0][2]*z+T[0][3], T[1][0]*x+T[1][1]*y+T[1][2]*z+T[1][3], T[2][0]*x+T[2][1]*y+T[2][2]*z+T[2][3])

def catmull_rom(ctrl, n_sub=10):
    pts = [ctrl[0]] + list(ctrl) + [ctrl[-1]]
    out = []
    for i in range(1, len(pts)-2):
        P0, P1, P2, P3 = pts[i-1], pts[i], pts[i+1], pts[i+2]
        for s in range(n_sub):
            t = s / n_sub; t2, t3 = t*t, t*t*t
            out.append(tuple(0.5*((2*P1[k])+(-P0[k]+P2[k])*t+(2*P0[k]-5*P1[k]+4*P2[k]-P3[k])*t2+(-P0[k]+3*P1[k]-3*P2[k]+P3[k])*t3) for k in range(3)))
    out.append(ctrl[-1])
    return out

def run(context):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    design.designType = adsk.fusion.DesignTypes.DirectDesignType
    root = design.rootComponent
    tbm = adsk.fusion.TemporaryBRepManager.get()

    q_p = [math.radians(x) for x in [-12, -76, -92, -102,  90, 0]]
    q_n = [math.radians(x) for x in [-12, -76, -92, -102, -90, 0]]
    fp, fn = ur12e_fk_mm(q_p), ur12e_fk_mm(q_n)
    fs = fp if fp[6][2][2] < fn[6][2][2] else fn
    T_sh, T_el, T_w1, T_t0 = fs[1], fs[2], fs[3], fs[6]

    p_sh = fpt(T_sh, 0, 0, 176.0); p_el = fpt(T_el, 0, 0, 176.0)
    p_eli = fpt(T_el, 0, 0, 42.0); p_w1i = fpt(T_w1, 0, 0, 42.0)

    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = "06_Dresspack_and_Swept_Umbilicals"

    def union_seg(solid_acc, p0, p1, r0, r1=None):
        if r1 is None: r1 = r0
        seg = tbm.createCylinderOrCone(pt(*p0), cm(r0), pt(*p1), cm(r1))
        sph = tbm.createSphere(pt(*p1), cm(r1))
        tbm.booleanOperation(seg, sph, adsk.fusion.BooleanTypes.UnionBooleanType)
        if solid_acc is None: return seg
        tbm.booleanOperation(solid_acc, seg, adsk.fusion.BooleanTypes.UnionBooleanType)
        return solid_acc

    dc03 = (-142.0, 78.0, -448.0)
    ua1 = (lerp3(p_sh, p_el, 0.23)[0]-72, lerp3(p_sh, p_el, 0.23)[1]+58, lerp3(p_sh, p_el, 0.23)[2]+15)
    ua2 = (lerp3(p_sh, p_el, 0.76)[0]-72, lerp3(p_sh, p_el, 0.76)[1]+58, lerp3(p_sh, p_el, 0.76)[2]+15)
    fa_r = lerp3(p_eli, p_w1i, 0.16); fa_f = lerp3(p_eli, p_w1i, 0.65)
    dc01_r = (fa_r[0], fa_r[1]-42, fa_r[2]+78)
    dc01_f = (fa_f[0]+34, fa_f[1]-62, fa_f[2]+110)
    qbh_s = fpt(T_t0, 0, 134, -62); qbh_b = fpt(T_t0, 0, 82, -82)
    apex = (0.46*dc01_f[0]+0.54*qbh_s[0]+15, 0.46*dc01_f[1]+0.54*qbh_s[1]-35, max(dc01_f[2], qbh_s[2])+165)

    qbh_pts = catmull_rom([(-360,195,-532), dc03, (-198,140,-165), (-168,158,185), ua1, ua2,
                           (p_el[0]-98, p_el[1]+38, p_el[2]+138), dc01_r, dc01_f, apex,
                           (qbh_s[0]-10, qbh_s[1]+6, qbh_s[2]+78), qbh_s, qbh_b], n_sub=7)
    cable_solid = None
    for i in range(len(qbh_pts)-1):
        cable_solid = union_seg(cable_solid, qbh_pts[i], qbh_pts[i+1], 17.0)
    b_qbh = comp.bRepBodies.add(cable_solid)
    b_qbh.name = "Primary_34mm_QBH_Umbilical"
    app.activeViewport.refresh()
