"""2D plane-stress BESO (Huang & Xie 2007) for Zing's flat printed parts. Units: mm, N, MPa."""

import numpy as np, scipy.sparse as sp, scipy.sparse.linalg as spl


def ke_q4(E=1.0, nu=0.35):
    k = [
        1 / 2 - nu / 6,
        1 / 8 + nu / 8,
        -1 / 4 - nu / 12,
        -1 / 8 + 3 * nu / 8,
        -1 / 4 + nu / 12,
        -1 / 8 - nu / 8,
        nu / 6,
        1 / 8 - 3 * nu / 8,
    ]
    return (
        E
        / (1 - nu**2)
        * np.array(
            [
                [k[0], k[1], k[2], k[3], k[4], k[5], k[6], k[7]],
                [k[1], k[0], k[7], k[6], k[5], k[4], k[3], k[2]],
                [k[2], k[7], k[0], k[5], k[6], k[3], k[4], k[1]],
                [k[3], k[6], k[5], k[0], k[7], k[2], k[1], k[4]],
                [k[4], k[5], k[6], k[7], k[0], k[1], k[2], k[3]],
                [k[5], k[4], k[3], k[2], k[1], k[0], k[7], k[6]],
                [k[6], k[3], k[4], k[1], k[2], k[7], k[0], k[5]],
                [k[7], k[2], k[1], k[4], k[3], k[6], k[5], k[0]],
            ]
        )
    )


def beso(x0, z0, h, nx, nz, design, solid, fixed_fn, loads, vf, t=8.0, E=2000.0, rmin=3.0, er=0.02, it=120):
    """design/solid: bool (nz,nx) element masks. fixed_fn(xn,zn)->bool node mask.
    loads: list of load cases, each list of (x, z, Fx, Fz) applied at the nearest node."""
    ne, nn = nx * nz, (nx + 1) * (nz + 1)
    nid = lambda i, j: j * (nx + 1) + i  # node (i along x, j along z)
    ex, ez = np.meshgrid(np.arange(nx), np.arange(nz))
    n1 = nid(ex, ez).ravel()
    n2 = n1 + 1
    n3 = n2 + nx + 1
    n4 = n1 + nx + 1
    edof = np.stack([2 * n1, 2 * n1 + 1, 2 * n2, 2 * n2 + 1, 2 * n3, 2 * n3 + 1, 2 * n4, 2 * n4 + 1], 1)
    KE = ke_q4() * E * t
    iK = np.repeat(edof, 8, 1).ravel()
    jK = np.tile(edof, 8).ravel()
    xn = x0 + h * (np.arange(nn) % (nx + 1))
    zn = z0 + h * (np.arange(nn) // (nx + 1))
    fix = np.where(fixed_fn(xn, zn))[0]
    fixdof = np.concatenate([2 * fix, 2 * fix + 1])
    free = np.setdiff1d(np.arange(2 * nn), fixdof)
    F = np.zeros((2 * nn, len(loads)))
    for c, case in enumerate(loads):
        for x, z, fx, fz in case:
            k = np.argmin((xn - x) ** 2 + (zn - z) ** 2)
            F[2 * k, c] += fx
            F[2 * k + 1, c] += fz
    # element centres + sensitivity filter weights
    cx = (x0 + h * (ex + 0.5)).ravel()
    cz = (z0 + h * (ez + 0.5)).ravel()
    act = design.ravel() | solid.ravel()
    idx = np.where(act)[0]
    from scipy.spatial import cKDTree

    tr = cKDTree(np.c_[cx[idx], cz[idx]])
    pairs = tr.query_pairs(rmin, output_type="ndarray")
    d = np.hypot(cx[idx[pairs[:, 0]]] - cx[idx[pairs[:, 1]]], cz[idx[pairs[:, 0]]] - cz[idx[pairs[:, 1]]])
    w = rmin - d
    H = sp.coo_matrix(
        (
            np.r_[w, w, np.full(len(idx), rmin)],
            (
                np.r_[pairs[:, 0], pairs[:, 1], np.arange(len(idx))],
                np.r_[pairs[:, 1], pairs[:, 0], np.arange(len(idx))],
            ),
        ),
        shape=(len(idx),) * 2,
    ).tocsr()
    Hs = np.asarray(H.sum(1)).ravel()
    x = np.where(act, 1.0, 1e-3)
    xmin = 1e-3
    vtarget = vf * design.sum() + solid.sum()
    old = None
    hist = []
    for k in range(it):
        sK = (KE.ravel()[None, :] * x[:, None] ** 3).ravel()
        K = sp.coo_matrix((sK, (iK, jK)), shape=(2 * nn,) * 2).tocsc()
        U = np.zeros_like(F)
        U[free] = spl.splu(K[free][:, free]).solve(F[free])
        alpha = np.zeros(ne)
        C = 0
        for c in range(F.shape[1]):
            ue = U[edof, c]
            ce = np.einsum("ij,jk,ik->i", ue, KE, ue)
            alpha += x**2 * ce
            C += (x**3 * ce).sum()
        a = np.zeros(ne)
        a[idx] = (H @ alpha[idx]) / Hs
        if old is not None:
            a = (a + old) / 2
        old = a.copy()
        hist.append(C)
        vol = max(vtarget, x[act].sum() * (1 - er))
        # bisection on threshold, design elements only
        lo, hi = a[design.ravel()].min(), a[design.ravel()].max()
        while (hi - lo) / max(hi, 1e-30) > 1e-6:
            th = (lo + hi) / 2
            xn_ = np.where(solid.ravel(), 1.0, np.where(design.ravel() & (a > th), 1.0, xmin))
            if xn_[act].sum() > vol:
                lo = th
            else:
                hi = th
        x = xn_
        if (
            k > 10
            and abs(x[act].sum() - vtarget) < 1
            and abs(sum(hist[-5:]) - sum(hist[-10:-5])) / sum(hist[-5:]) < 1e-3
        ):
            break
    # von Mises in final design, worst case
    nu = 0.35
    D = E / (1 - nu**2) * np.array([[1, nu, 0], [nu, 1, 0], [0, 0, (1 - nu) / 2]])
    B = np.array([[-1, 0, 1, 0, 1, 0, -1, 0], [0, -1, 0, -1, 0, 1, 0, 1], [-1, -1, -1, 1, 1, 1, 1, -1]]) / (
        2 * h
    )  # centre point
    vm = np.zeros(ne)
    for c in range(F.shape[1]):
        s = (D @ B @ U[edof, c].T).T
        vm = np.maximum(vm, np.sqrt(s[:, 0] ** 2 - s[:, 0] * s[:, 1] + s[:, 1] ** 2 + 3 * s[:, 2] ** 2))
    vm[x < 0.5] = 0
    return x.reshape(nz, nx), vm.reshape(nz, nx), hist, k + 1
