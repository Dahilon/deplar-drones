"""Highland VTOL v1 - the one place for every dimension (mm, g).
x = toward the tail, y = right wing, z = up. Origin: wing leading edge on the centre line, at spar-tube height."""
import numpy as np
NAME = 'Highland VTOL v1'
# ---- air: Addis Ababa design case
ALT, T_C = 2400., 30.
RHO = 101325*(1-2.25577e-5*ALT)**5.25588/(287.05*(T_C+273.15)); MU = 1.87e-5; RHO0 = 1.225; G = 9.81
# ---- wing: centre panel (constant chord, carries booms and body) + two tapered outer panels
SPAN = 2600.; YC = 450.; C0 = 330.; CT = 210.
M, P, T = .04, .4, .15                         # NACA 4415: thick, near-flat bottom, easy to hot-wire
XS = .30; XT = XS*C0                           # spar tube at 30 % chord everywhere, so it is one straight tube
X_PIN = 235.                                   # rear alignment pin
AIL_Y0, AIL_Y1, AIL_C = 780., 1240., .25
# ---- the one tube size used for spar and booms
TUBE_D, TUBE_T = 25., 1.5; SPAR_L = 1650.
# ---- booms, lift motors
YB = 400.; ZB = -41.; X_FM, X_RM = -395., 605.
LPROP_R = 254.; ZLP = 24.                      # 20 x 6 in lift propeller, height of its disc
XB0, XB1 = -427., 1088.
# ---- tail
X_ST, C_ST, B_ST, Z_ST = 906., 180., 760., -14.; TT = .10; ELE_C = .30; INC_ST = -2.0
FIN_H, FIN_C0, FIN_C1, X_FIN = 250., 190., 125., 898.
# ---- body
XN, XF = -480., 398.                           # nose tip, motor firewall
BW, ZTOP, ZBOT = 170., 24., -166.; SKIN_F = .8
Z_TH = -62.; CPROP_R = 190.5; X_CP = 447.      # cruise propeller 15 x 8, its thrust line and disc
Z_GND = -335.; GEAR_X = (-150., 262.); GEAR_Y = 225.; GEAR_W, GEAR_T = 30., 5.
# ---- battery: 2 packs, each 6S3P of 21700 cells, side by side
PACK = (140., 70., 78.); X_BAT = -108.; CELL_WH, CELLS, PACK_EXTRA = 18., 36, 1.13
def chord(y):
    y = abs(y); return C0 if y <= YC else C0+(CT-C0)*(y-YC)/(SPAN/2-YC)
def xle(y): return XT-XS*chord(y)
def camber(x, m=M, p=P):
    x = np.asarray(x, float); return np.where(x < p, m/p**2*(2*p*x-x*x), m/(1-p)**2*((1-2*p)+2*p*x-x*x))
def thick(x, t=T):
    x = np.asarray(x, float); return 5*t*(.2969*np.sqrt(x)-.1260*x-.3516*x**2+.2843*x**3-.1036*x**4)
def foil(c, x0=0., m=M, p=P, t=T, n=41, te=.8, z0=None):
    """closed loop of points, tail edge -> top -> nose -> bottom -> tail edge; tail edge opened to `te` mm so it can be made"""
    b = (1-np.cos(np.linspace(0, np.pi, n)))/2; cm = camber(b, m, p) if m else 0*b; h = thick(b, t)*c+b*te/2
    zs = float(camber(XS, m, p))*c if m else 0.
    if z0 is not None: zs = -z0
    up = np.c_[x0+b*c, cm*c+h-zs]; lo = np.c_[x0+b*c, cm*c-h-zs]; return np.vstack([up[::-1], lo[1:]])
def area_mac():
    y = np.linspace(0, SPAN/2, 4001); c = np.array([chord(a) for a in y]); S = 2*np.trapezoid(c, y)
    return S, 2*np.trapezoid(c*c, y)/S, 2*np.trapezoid(c*np.array([xle(a) for a in y]), y)/S
