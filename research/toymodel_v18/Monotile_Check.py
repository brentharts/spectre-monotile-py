"""Exact checks for the mass shell of a proposed monotile Majorana extension.

Run python3 Monotile_Check.py with SymPy and NumPy. No network or second
file is required. Tested with SymPy 1.14.0. No floating point eigensolver.
The finite input, reproduced at the end of the file, is the 380-corner
uniform-flux sector from Moving_Curvature_Verification.zip / corners.json
plus the icosahedral adjacency from matter.py. The planar continuation
and restricted flip dynamics are hypotheses, not extracted observations.
"""
import numpy as np
import sympy as sp
from itertools import product

Q = sp.Rational
x = sp.Symbol('x')


def must(claim, label):
    if not claim:
        raise ArithmeticError(label)


def same(A, B):
    return np.array_equal(A, B)


def system(data):
    n = 380
    ed = data['edges']
    must(len(ed) == len({(i,j) for i,j,v in ed}) == 450, 'edges')
    links = [[] for _ in range(n)]
    for i,j,v in ed:
        must(0 <= i < j < n and abs(v) == 1, 'input')
        links[i].append((j,v))
        links[j].append((i,-v))
    must(all(links), 'isolated')
    indices = [j for row in links for j,v in row]
    signs = np.array([v for row in links for j,v in row], dtype=object)
    starts = np.cumsum([0]+[len(row) for row in links[:-1]])
    def S(V): # Applying the real skew matrix, with Python integers.
        return np.add.reduceat(signs[:,None]*V[indices], starts, axis=0)
    X = np.zeros((n,12), dtype=object)
    for i,hole in enumerate(data['holes']):
        X[hole,i] = 1
    must(same(X.T@X,10*np.eye(12,dtype=object)), 'hole probes')
    return S,X


def spectrum(S):
    # tr[(-S^2)^k]=||S^k||_F^2. Each value belongs to a +/- pair.
    # Newton identities recover the polynomial on one copy of each pair.
    power = np.eye(380,dtype=object)
    c, p = [1], [0]
    for k in range(1,191):
        power = S(power)
        v = (power*power).sum()
        must(v%2 == 0,'paired moments')
        p.append(v//2)
        a,r = divmod(-sum(c[k-j]*p[j] for j in range(1,k+1)), k)
        must(r==0, 'Newton identities')
        c.append(a)
    P = sp.Poly.from_list(c, x, domain=sp.ZZ)
    factors = P.factor_list()[1]
    interval = (0,Q(1,100))
    counts = [(f.degree(),m,f.count_roots(*interval)) for f,m in factors]
    print('degree, multiplicity in paired polynomial, small root count', counts)
    must(sorted(counts)==[(2,2,0),(4,2,0),(6,2,0),(13,4,0),(19,6,1)], 'spectrum')
    R = P.sqf_part()
    must(R.degree()==44 and R.eval(0) and R.eval(Q(1,100)), 'root isolation')
    lo,hi = R.refine_root(*interval,eps=Q(1,10**65))
    must(R.eval(lo)*R.eval(hi)<0, 'simple root')
    return R,(lo,hi)


def shells(A):
    # Positive face orientation is fixed by the ordered face (0,1,2).
    # For each distance-two end point choose the positively turning path.
    adj=[set() for _ in range(12)]
    for i,j in ICO:
        adj[i].add(j)
        adj[j].add(i)
    F={}
    stack=[(0,1,2)]
    while stack:
        i,j,k=stack.pop()
        if (i,j) in F:
            must(F[i,j]==k,'orientation')
            continue
        F[i,j]=k
        ell, = (adj[i]&adj[j])-{k}
        stack.extend([(j,k,i),(k,i,j),(j,i,ell)])
    must(len(F)==60 and all(A[i,j]*A[j,l]*A[l,i]==1 for (i,j),l in F.items()),'uniform chirality')
    B=np.zeros_like(A)
    for (i,j),ell in F.items():
        k=F[ell,j]
        B[i,k]=A[i,j]*A[j,k]
    I=np.eye(12,dtype=object)
    must(same(A.T,-A) and same(B.T,-B),'skew')
    must(same(A@A,-5*I) and same(B@B,-5*I) and same(A@B,-B@A),'Clifford identities')
    C=(A@B)//5
    must(same(A@B,5*C) and same(C@C,-I) and same(C.T,-C),'antipodes')
    must(same(abs(A)+abs(B)+abs(C)+I,np.ones((12,12),dtype=object)),'shell supports')
    return A,B,C


def box(poly, interval):
    # Horner enclosure over the exact rational interval for the root.
    L=U=sp.Integer(0)
    for c in poly.all_coeffs():
        w=[a*b for a in (L,U) for b in interval]
        L,U=min(w)+c,max(w)+c
    return L,U


def divide(num,den,root):
    nl,nh=box(num,root)
    dl,dh=box(den,root)
    must(dl*dh>0,'nonzero denominator')
    q=[a/b for a in (nl,nh) for b in (dl,dh)]
    return min(q),max(q)


def bound(name,poly1,poly2,root,digits):
    l,h=divide(poly1,poly2,root)
    scale=10**digits
    low=int(sp.floor(l*scale))
    upper=int(sp.ceiling(h*scale))
    must(upper-low==1,name)
    print(f'{low}/{scale} < {name} < {upper}/{scale}')
    return l,h


def projection(S,X,R,root):
    I=np.eye(12,dtype=object)
    V=X
    even,odd=[],[]
    for k in range(R.degree()):
        W=S(V)
        even.append(X.T@V)
        odd.append(X.T@W)
        V=-S(W)
    # The sign of the first nonzero odd moment fixes the reference A.
    must(all(not np.any(M) for M in odd[:3]),'short walks')
    A,B,C=shells(-odd[3])
    coefficients=[]
    for M,N in zip(even,odd):
        must(same(M,M[0,0]*I),'scalar Gram moment')
        vals=[np.sum(G*N)//np.sum(G*G) for G in (A,B,C)]
        must(same(N,vals[0]*A+vals[1]*B+vals[2]*C),'odd shell moment')
        coefficients.append([M[0,0]]+vals)
    # If R(y)=(y-lambda) sum_j q_j(lambda) y^j, q_j are obtained
    # by synthetic division. P_lambda=sum q_j M^j / R'(lambda).
    c=R.all_coeffs()
    def weighted(column):
        h=[]
        for r in range(len(column)):
            h.append(sum(c[len(column)-1-r-j]*column[j]
                         for j in range(len(column)-r)))
        return sp.Poly.from_list(h[::-1],x,domain=sp.ZZ)
    w,t,s,b=[weighted(col) for col in zip(*coefficients)]
    must(divide(w,R.diff(),root)[0]>0,'projected Gram positive')
    bound('t',t,w,root,16)
    bound('s',s,w,root,16)
    bound('b',b,w,root,16)
    l,h=bound('s/t',s,t,root,16)
    must(l>Q(1,2) and h<Q(13,25),'range')
    Rlow=[f for f,m in R.factor_list()[1] if f.count_roots(0,Q(1,100))][0]
    must((5*t*t+5*s*s+b*b-sp.Poly(x,x)*w*w).rem(Rlow).is_zero,'projected square')
    print('PASS  44 even and 44 odd moments, 12-dimensional projection, exact squared energy')


def planar():
    z1,z2,t,s=sp.symbols('z1 z2 t s', nonzero=True)
    X,Y,Z=[sp.Matrix(M) for M in ([[0,1],[1,0]],[[0,-sp.I],[sp.I,0]],[[1,0],[0,-1]])]
    T=[z1*X,z2*Z,sp.I*z2/z1*Y]
    U=[T[0]*T[1],T[1]*T[2],-T[2]*T[0].inv()]
    H=sp.I*sum((w*(M-M.inv()) for w,group in ((t,T),(s,U)) for M in group),sp.zeros(2))
    sn=lambda z:(z-1/z)/(2*sp.I)
    cs=lambda z:(z+1/z)/2
    A=sp.Matrix([sn(z1),cs(z2/z1),sn(z2)])
    B=sp.Matrix([sn(z2**2/z1),-cs(z1*z2),sn(z1**2/z2)])
    D=t*A+s*B
    must((H+2*(D[0]*X+D[1]*Y+D[2]*Z)).applyfunc(sp.expand)==sp.zeros(2),'oriented hops')
    must((H**2-4*D.dot(D)*sp.eye(2)).applyfunc(sp.expand)==sp.zeros(2),'Bloch square')
    must(sp.expand(A.dot(B)-2*A.dot(A)+3)==0,'mixed term')
    R=1-z1**2-z2**2
    Rc=1-z1**-2-z2**-2
    must(sp.expand(4*A.dot(A)-3-R*Rc)==0,'gap lower bound')
    L=(z1**2+z2**2-z1**2*z2**2)
    Lc=L.subs({z1:1/z1,z2:1/z2}, simultaneous=True)
    must(sp.expand(4*(3-B.dot(B))-6*R*Rc-Lc*R**2-L*Rc**2)==0,'gap auxiliary identity')
    a,Xp,Yp=sp.symbols('a Xp Yp',real=True)
    u=sp.pi/6+a*Xp
    v=-sp.pi/6+a*(Xp+sp.sqrt(3)*Yp)/2
    d=sp.Matrix([t*sp.sin(u)+s*sp.sin(2*v-u),t*sp.cos(v-u)-s*sp.cos(u+v),
                 t*sp.sin(v)+s*sp.sin(2*u-v)])
    E2=4*d.dot(d)
    f=t*t+4*t*s
    expected=[3*(t-2*s)**2,0,3*(f-6*s*s)*(Xp**2+Yp**2),
              -sp.sqrt(3)*f*Xp*(Xp**2-3*Yp**2),Q(3,4)*(18*s*s-f)*(Xp**2+Yp**2)**2]
    for j,target in enumerate(expected):
        coef=sp.diff(E2,a,j).subs(a,0)/sp.factorial(j)
        must(sp.simplify(coef-target)==0,'order '+str(j))
    # Columns are the constant and the two linear coefficient vectors.
    frame=sp.Matrix([[-1,-sp.sqrt(3),0],[-1,sp.sqrt(3)/2,-Q(3,2)],[1,-sp.sqrt(3)/2,-Q(3,2)]])
    must(frame.T*frame == sp.diag(3,Q(9,2),Q(9,2)), 'orthogonal frame')
    linear=-2*(d.subs(a,0)+a*d.diff(a).subs(a,0))
    must((linear-frame*sp.Matrix([t-2*s,a*t*Xp,a*t*Yp])).applyfunc(sp.expand)==sp.zeros(3,1),'linearized operator')
    print('PASS  planar signed shifts, spectral identities, expansion through fourth order, orthogonal frame')


def strips():
    # Enumerate every configuration of a length-eight strip of disjoint
    # diamonds on the periodic 8 by 8 triangular lattice.
    N=8
    V=lambda x,y:(x%N,y%N)
    faces=[{V(i,j),V(i+1,j),q} for i,j in product(range(N),repeat=2)
           for q in (V(i,j+1),V(i+1,j-1))]
    for bits in product((0,1),repeat=N):
        edges=set()
        for f in faces:
            for i in f:
                for j in f:
                    if i<j: edges.add((i,j))
        for j,n in enumerate(bits):
            if n:
                edges.remove(((0,j),(1,j)))
                xy=(V(0,j+1),V(1,j-1))
                must(xy not in edges,'legal flip')
                edges.add(xy)
        q={v:6 for v in product(range(N),repeat=2)}
        for a,b in edges:
            q[a]-=1
            q[b]-=1
        for j in range(N):
            must(q[0,j]==bits[j]-bits[j-1] and q[1,j]==bits[j]-bits[(j+1)%N],'strip charges')
        must(sum(w*w for w in q.values())==2*sum(bits[j]!=bits[j-1] for j in range(N)),'strip cost')
    print('PASS  256 flip configurations on an 8 by 8 torus')


# Compact signed edges and unordered hole probes from the supplied archive.
ICO = [(0, 1), (0, 2), (0, 3), (0, 4), (0, 5), (1, 2), (1, 3), (1, 6), (1, 7), (2, 5), (2, 7), (2, 8),
 (3, 4), (3, 6), (3, 10), (4, 5), (4, 9), (4, 10), (5, 8), (5, 9), (6, 7), (6, 10), (6, 11),
 (7, 8), (7, 11), (8, 9), (8, 11), (9, 10), (9, 11), (10, 11)]
DATA = {'edges': [[0, 121, 1], [0, 123, 1], [1, 10, 1], [1, 241, 1], [1, 243, 1], [2, 244, 1],
           [2, 245, 1], [3, 114, 1], [3, 236, 1], [3, 242, 1], [4, 36, 1], [4, 246, 1],
           [4, 248, 1], [5, 235, 1], [5, 247, 1], [6, 227, 1], [6, 249, 1], [7, 63, 1],
           [7, 126, 1], [7, 127, 1], [8, 16, 1], [8, 250, -1], [8, 253, 1], [9, 211, 1],
           [9, 256, 1], [10, 251, 1], [10, 252, 1], [11, 42, 1], [11, 254, 1], [11, 255, 1],
           [12, 244, 1], [12, 257, 1], [13, 228, 1], [13, 249, 1], [14, 23, 1], [14, 263, 1],
           [14, 264, 1], [15, 267, 1], [15, 269, 1], [16, 261, 1], [16, 262, 1], [17, 49, 1],
           [17, 265, 1], [17, 266, 1], [18, 256, 1], [18, 270, 1], [19, 225, 1], [19, 228, 1],
           [20, 116, -1], [20, 239, 1], [20, 271, 1], [21, 131, 1], [21, 132, 1], [22, 178, 1],
           [22, 238, 1], [23, 268, 1], [23, 272, 1], [24, 56, 1], [24, 273, 1], [24, 274, 1],
           [25, 222, 1], [25, 267, 1], [26, 188, 1], [26, 189, 1], [27, 87, 1], [27, 183, 1],
           [27, 275, 1], [28, 179, 1], [28, 182, 1], [29, 60, 1], [29, 130, 1], [29, 145, -1],
           [30, 117, 1], [30, 237, 1], [30, 240, -1], [31, 84, 1], [31, 176, 1], [31, 180, 1],
           [32, 175, 1], [32, 177, 1], [33, 196, 1], [33, 245, 1], [34, 93, 1], [34, 278, 1],
           [34, 279, 1], [35, 288, 1], [35, 289, 1], [36, 280, 1], [36, 281, -1], [37, 90, 1],
           [37, 276, 1], [37, 277, 1], [38, 187, 1], [38, 247, 1], [39, 209, 1], [39, 211, 1],
           [40, 100, 1], [40, 283, 1], [40, 284, 1], [41, 198, 1], [41, 201, 1], [42, 285, 1],
           [42, 286, -1], [43, 83, 1], [43, 128, 1], [43, 129, 1], [44, 97, 1], [44, 200, 1],
           [44, 282, 1], [45, 197, 1], [45, 257, 1], [46, 218, 1], [46, 269, 1], [47, 107, 1],
           [47, 219, 1], [47, 293, 1], [48, 147, 1], [48, 148, 1], [49, 294, 1], [49, 295, -1],
           [50, 103, 1], [50, 291, 1], [50, 292, 1], [51, 185, 1], [51, 223, 1], [52, 210, 1],
           [52, 270, 1], [53, 173, 1], [53, 178, 1], [54, 80, 1], [54, 174, 1], [54, 296, 1],
           [55, 133, 1], [55, 224, 1], [56, 298, 1], [56, 299, -1], [57, 110, 1], [57, 221, 1],
           [57, 297, 1], [58, 220, 1], [58, 222, 1], [59, 120, 1], [59, 134, 1], [60, 146, -1],
           [60, 164, 1], [61, 69, 1], [61, 135, -1], [61, 139, 1], [62, 142, 1], [62, 144, 1],
           [63, 137, -1], [63, 138, 1], [64, 109, 1], [64, 140, -1], [64, 141, 1], [65, 131, 1],
           [65, 149, 1], [66, 122, 1], [66, 134, 1], [67, 76, 1], [67, 150, 1], [67, 151, 1],
           [68, 152, 1], [68, 155, 1], [69, 136, -1], [69, 143, 1], [70, 102, 1], [70, 154, -1],
           [70, 159, 1], [71, 142, 1], [71, 158, 1], [72, 121, 1], [72, 122, 1], [73, 82, -1],
           [73, 124, 1], [73, 163, 1], [74, 185, 1], [74, 204, 1], [75, 287, 1], [75, 290, 1],
           [76, 153, 1], [76, 160, 1], [77, 95, 1], [77, 161, -1], [77, 162, 1], [78, 152, 1],
           [78, 157, 1], [79, 132, 1], [79, 133, 1], [80, 169, -1], [80, 170, 1], [81, 173, 1],
           [81, 175, 1], [82, 125, 1], [82, 166, 1], [83, 167, 1], [83, 168, 1], [84, 171, -1],
           [84, 172, 1], [85, 179, 1], [85, 223, 1], [86, 182, 1], [86, 204, 1], [87, 181, -1],
           [87, 184, 1], [88, 187, 1], [88, 188, 1], [89, 96, 1], [89, 203, 1], [89, 258, 1],
           [90, 186, 1], [90, 190, 1], [91, 260, 1], [91, 288, 1], [92, 287, 1], [92, 289, 1],
           [93, 191, -1], [93, 194, 1], [94, 196, 1], [94, 197, 1], [95, 192, 1], [95, 193, 1],
           [96, 165, 1], [96, 259, 1], [97, 195, 1], [97, 199, 1], [98, 157, 1], [98, 198, 1],
           [99, 155, 1], [99, 201, 1], [100, 202, -1], [100, 206, 1], [101, 209, 1],
           [101, 210, 1], [102, 156, 1], [102, 205, 1], [103, 207, 1], [103, 208, 1],
           [104, 260, 1], [104, 290, 1], [105, 147, 1], [105, 158, 1], [106, 144, 1],
           [106, 148, 1], [107, 214, -1], [107, 215, 1], [108, 218, 1], [108, 220, 1],
           [109, 212, 1], [109, 213, 1], [110, 216, 1], [110, 217, 1], [111, 149, 1],
           [111, 224, 1], [112, 120, 1], [112, 123, 1], [113, 225, 1], [113, 226, 1],
           [114, 230, 1], [114, 231, 1], [115, 189, 1], [115, 235, 1], [116, 229, -1],
           [116, 233, 1], [117, 232, 1], [117, 234, 1], [118, 177, 1], [118, 238, 1],
           [119, 226, 1], [119, 227, 1], [120, 301, 1], [121, 300, 1], [122, 312, 1],
           [123, 310, 1], [124, 300, 1], [125, 319, 1], [126, 301, 1], [127, 302, -1],
           [128, 304, 1], [129, 302, 1], [130, 329, 1], [131, 303, 1], [132, 304, 1],
           [133, 321, 1], [134, 306, 1], [135, 306, 1], [136, 313, 1], [137, 307, 1],
           [138, 303, 1], [139, 307, 1], [140, 309, 1], [141, 307, 1], [142, 308, 1],
           [143, 308, 1], [144, 309, 1], [145, 302, 1], [146, 310, 1], [147, 342, 1],
           [148, 343, 1], [149, 311, 1], [150, 312, 1], [151, 313, 1], [152, 314, 1],
           [153, 314, 1], [154, 315, 1], [155, 315, 1], [156, 339, 1], [157, 320, 1],
           [158, 316, 1], [159, 313, 1], [160, 317, 1], [161, 318, 1], [162, 317, -1],
           [163, 317, 1], [164, 319, 1], [165, 338, 1], [166, 356, 1], [167, 322, 1],
           [168, 305, 1], [169, 321, 1], [170, 322, -1], [171, 324, 1], [172, 322, 1],
           [173, 323, 1], [174, 323, 1], [175, 324, 1], [176, 375, 1], [177, 354, 1],
           [178, 373, 1], [179, 325, 1], [180, 325, 1], [181, 326, 1], [182, 326, 1],
           [183, 375, 1], [184, 327, 1], [185, 329, 1], [186, 330, 1], [187, 330, 1],
           [188, 328, 1], [189, 352, 1], [190, 327, 1], [191, 332, 1], [192, 333, 1],
           [193, 320, 1], [194, 333, 1], [195, 335, 1], [196, 334, 1], [197, 335, 1],
           [198, 336, 1], [199, 333, 1], [200, 336, 1], [201, 337, 1], [202, 337, 1],
           [203, 327, 1], [204, 338, 1], [205, 316, 1], [206, 339, 1], [207, 341, 1],
           [208, 339, 1], [209, 340, 1], [210, 341, 1], [211, 364, 1], [212, 344, 1],
           [213, 311, 1], [214, 343, 1], [215, 344, 1], [216, 346, 1], [217, 344, 1],
           [218, 345, 1], [219, 345, 1], [220, 346, 1], [221, 379, 1], [222, 374, 1],
           [223, 305, 1], [224, 347, 1], [225, 348, 1], [226, 349, 1], [227, 355, 1],
           [228, 366, 1], [229, 350, 1], [230, 349, 1], [231, 350, 1], [232, 352, 1],
           [233, 353, 1], [234, 350, 1], [235, 351, 1], [236, 351, 1], [237, 375, -1],
           [238, 353, 1], [239, 372, 1], [240, 354, 1], [241, 355, 1], [242, 357, 1],
           [243, 357, -1], [244, 358, 1], [245, 359, 1], [246, 359, 1], [247, 360, 1],
           [248, 357, 1], [249, 361, 1], [250, 361, 1], [251, 362, 1], [252, 358, 1],
           [253, 362, -1], [254, 364, 1], [255, 362, 1], [256, 363, 1], [257, 365, 1],
           [258, 367, 1], [259, 319, 1], [260, 367, 1], [261, 368, 1], [262, 363, 1],
           [263, 366, 1], [264, 368, -1], [265, 370, 1], [266, 368, 1], [267, 369, 1],
           [268, 369, 1], [269, 370, 1], [270, 371, 1], [271, 348, 1], [272, 372, 1],
           [273, 373, 1], [274, 372, 1], [275, 328, 1], [276, 376, 1], [277, 331, 1],
           [278, 376, 1], [279, 334, 1], [280, 376, 1], [281, 360, 1], [282, 377, 1],
           [283, 377, 1], [284, 340, 1], [285, 377, 1], [286, 365, 1], [287, 318, 1],
           [288, 331, 1], [289, 332, 1], [290, 356, 1], [291, 378, 1], [292, 342, 1],
           [293, 378, 1], [294, 378, 1], [295, 371, 1], [296, 379, 1], [297, 347, 1],
           [298, 379, 1], [299, 374, 1]],
 'holes': [[0, 59, 66, 72, 112, 120, 121, 122, 123, 134],
           [28, 51, 74, 85, 86, 179, 182, 185, 204, 223],
           [35, 75, 91, 92, 104, 260, 287, 288, 289, 290],
           [21, 55, 65, 79, 111, 131, 132, 133, 149, 224],
           [48, 62, 71, 105, 106, 142, 144, 147, 148, 158],
           [41, 68, 78, 98, 99, 152, 155, 157, 198, 201],
           [22, 32, 53, 81, 118, 173, 175, 177, 178, 238],
           [5, 26, 38, 88, 115, 187, 188, 189, 235, 247],
           [2, 12, 33, 45, 94, 196, 197, 244, 245, 257],
           [9, 18, 39, 52, 101, 209, 210, 211, 256, 270],
           [15, 25, 46, 58, 108, 218, 220, 222, 267, 269],
           [6, 13, 19, 113, 119, 225, 226, 227, 228, 249]]}

if __name__ == '__main__':
    planar()
    strips()
    S,X=system(DATA)
    R,root=spectrum(S)
    projection(S,X,R,root)
