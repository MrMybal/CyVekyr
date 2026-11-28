// Templated SIMD kernels. Included by each ISA translation unit INSIDE an anonymous namespace,
// after it defined: struct V (W, load, store, splat, + - * /), mask type M, cmpGt, cmpLt, mand,
// select(m, a, b) (= m ? a : b), vsqrt.
//
// Rules for bit-exact parity: only IEEE-exact lane operations (+ - * / sqrt, compares, selects),
// identical evaluation order in every ISA, no FMA, no reciprocal approximations, no unary minus
// (we always write 0 - x so that signed zeros match across ISAs).

inline V vmaxv(V a, V b) { return select(cmpGt(a, b), a, b); }

template <typename Dummy = void>
void kernelSquaredDistances(const float* ax, const float* ay, const float* az, const float* bx, const float* by,
                            const float* bz, float* out, u32 count) {
    for (u32 i = 0; i < count; i += V::W) {
        const V dx = V::load(ax + i) - V::load(bx + i);
        const V dy = V::load(ay + i) - V::load(by + i);
        const V dz = V::load(az + i) - V::load(bz + i);
        const V r = (dx * dx + dy * dy) + dz * dz;
        r.store(out + i);
    }
}

/// RVO2 ORCA line construction, all three branches evaluated then blended.
template <typename Dummy = void>
void kernelOrcaLines2D(const cyvekyr::simd::OrcaLineInputs& in, const cyvekyr::simd::OrcaLineOutputs& out,
                       u32 count) {
    const V zero = V::splat(0.0f);
    const V one = V::splat(1.0f);
    const V half = V::splat(0.5f);
    const V eps = V::splat(1e-12f);
    const V invTau = V::splat(in.invTimeHorizon);
    const V invDt = V::splat(in.invTimeStep);
    const V velX = V::splat(in.velX);
    const V velY = V::splat(in.velY);
    for (u32 i = 0; i < count; i += V::W) {
        const V rpx = V::load(in.relPosX + i);
        const V rpy = V::load(in.relPosY + i);
        const V rvx = V::load(in.relVelX + i);
        const V rvy = V::load(in.relVelY + i);
        const V cr = V::load(in.combinedRadius + i);

        const V distSq = rpx * rpx + rpy * rpy;
        const V crSq = cr * cr;

        // --- No collision: cut-off circle or legs ---
        const V wx = rvx - invTau * rpx;
        const V wy = rvy - invTau * rpy;
        const V wLenSq = wx * wx + wy * wy;
        const V dot1 = wx * rpx + wy * rpy;
        const M cutoff = mand(cmpLt(dot1, zero), cmpGt(dot1 * dot1, crSq * wLenSq));

        const V wLen = vsqrt(wLenSq);
        const V wLenSafe = select(cmpGt(wLen, eps), wLen, one);
        const V uwx = wx / wLenSafe;
        const V uwy = wy / wLenSafe;
        const V dirCx = uwy;
        const V dirCy = zero - uwx;
        const V kC = cr * invTau - wLen;
        const V uCx = kC * uwx;
        const V uCy = kC * uwy;

        const V leg = vsqrt(vmaxv(distSq - crSq, zero));
        const V distSafe = select(cmpGt(distSq, eps), distSq, one);
        const V detv = rpx * wy - rpy * wx;
        const M leftLeg = cmpGt(detv, zero);
        const V dirLx = (rpx * leg - rpy * cr) / distSafe;
        const V dirLy = (rpx * cr + rpy * leg) / distSafe;
        const V dirRx = zero - (rpx * leg + rpy * cr) / distSafe;
        const V dirRy = zero - (rpy * leg - rpx * cr) / distSafe;
        const V dirLegX = select(leftLeg, dirLx, dirRx);
        const V dirLegY = select(leftLeg, dirLy, dirRy);
        const V dot2 = rvx * dirLegX + rvy * dirLegY;
        const V uLx = dot2 * dirLegX - rvx;
        const V uLy = dot2 * dirLegY - rvy;

        // --- Collision: project on cut-off circle of time step ---
        const V wcx = rvx - invDt * rpx;
        const V wcy = rvy - invDt * rpy;
        const V wcLen = vsqrt(wcx * wcx + wcy * wcy);
        const V wcLenSafe = select(cmpGt(wcLen, eps), wcLen, one);
        const V uwcx = wcx / wcLenSafe;
        const V uwcy = wcy / wcLenSafe;
        const V dirXx = uwcy;
        const V dirXy = zero - uwcx;
        const V kX = cr * invDt - wcLen;
        const V uXx = kX * uwcx;
        const V uXy = kX * uwcy;

        const M noCollision = cmpGt(distSq, crSq);
        const V dirx = select(noCollision, select(cutoff, dirCx, dirLegX), dirXx);
        const V diry = select(noCollision, select(cutoff, dirCy, dirLegY), dirXy);
        const V ux = select(noCollision, select(cutoff, uCx, uLx), uXx);
        const V uy = select(noCollision, select(cutoff, uCy, uLy), uXy);

        (velX + half * ux).store(out.pointX + i);
        (velY + half * uy).store(out.pointY + i);
        dirx.store(out.dirX + i);
        diry.store(out.dirY + i);
    }
}

/// RVO2-3D ORCA plane construction.
template <typename Dummy = void>
void kernelOrcaPlanes3D(const cyvekyr::simd::OrcaPlaneInputs& in, const cyvekyr::simd::OrcaPlaneOutputs& out,
                        u32 count) {
    const V zero = V::splat(0.0f);
    const V one = V::splat(1.0f);
    const V half = V::splat(0.5f);
    const V eps = V::splat(1e-12f);
    const V invTau = V::splat(in.invTimeHorizon);
    const V invDt = V::splat(in.invTimeStep);
    const V velX = V::splat(in.velX);
    const V velY = V::splat(in.velY);
    const V velZ = V::splat(in.velZ);
    for (u32 i = 0; i < count; i += V::W) {
        const V rpx = V::load(in.relPosX + i);
        const V rpy = V::load(in.relPosY + i);
        const V rpz = V::load(in.relPosZ + i);
        const V rvx = V::load(in.relVelX + i);
        const V rvy = V::load(in.relVelY + i);
        const V rvz = V::load(in.relVelZ + i);
        const V cr = V::load(in.combinedRadius + i);

        const V distSq = (rpx * rpx + rpy * rpy) + rpz * rpz;
        const V crSq = cr * cr;

        // Cut-off sphere
        const V wx = rvx - invTau * rpx;
        const V wy = rvy - invTau * rpy;
        const V wz = rvz - invTau * rpz;
        const V wLenSq = (wx * wx + wy * wy) + wz * wz;
        const V dotP = (wx * rpx + wy * rpy) + wz * rpz;
        const M cutoff = mand(cmpLt(dotP, zero), cmpGt(dotP * dotP, crSq * wLenSq));
        const V wLen = vsqrt(wLenSq);
        const V wLenSafe = select(cmpGt(wLen, eps), wLen, one);
        const V ncx = wx / wLenSafe;
        const V ncy = wy / wLenSafe;
        const V ncz = wz / wLenSafe;
        const V kC = cr * invTau - wLen;

        // Cone side
        const V a = distSq;
        const V b = (rpx * rvx + rpy * rvy) + rpz * rvz;
        const V cx = rpy * rvz - rpz * rvy;
        const V cy = rpz * rvx - rpx * rvz;
        const V cz = rpx * rvy - rpy * rvx;
        const V crossSq = (cx * cx + cy * cy) + cz * cz;
        const V rvSq = (rvx * rvx + rvy * rvy) + rvz * rvz;
        const V denomRaw = distSq - crSq;
        const V denom = select(cmpGt(denomRaw, eps), denomRaw, eps);
        const V c = rvSq - crossSq / denom;
        const V disc = vmaxv(b * b - a * c, zero);
        const V aSafe = select(cmpGt(a, eps), a, one);
        const V t = (b + vsqrt(disc)) / aSafe;
        const V wwx = rvx - t * rpx;
        const V wwy = rvy - t * rpy;
        const V wwz = rvz - t * rpz;
        const V wwLen = vsqrt((wwx * wwx + wwy * wwy) + wwz * wwz);
        const V wwLenSafe = select(cmpGt(wwLen, eps), wwLen, one);
        const V nlx = wwx / wwLenSafe;
        const V nly = wwy / wwLenSafe;
        const V nlz = wwz / wwLenSafe;
        const V kL = cr * t - wwLen;

        // Collision
        const V wcx = rvx - invDt * rpx;
        const V wcy = rvy - invDt * rpy;
        const V wcz = rvz - invDt * rpz;
        const V wcLen = vsqrt((wcx * wcx + wcy * wcy) + wcz * wcz);
        const V wcLenSafe = select(cmpGt(wcLen, eps), wcLen, one);
        const V nxx = wcx / wcLenSafe;
        const V nxy = wcy / wcLenSafe;
        const V nxz = wcz / wcLenSafe;
        const V kX = cr * invDt - wcLen;

        const M noCollision = cmpGt(distSq, crSq);
        const V nx = select(noCollision, select(cutoff, ncx, nlx), nxx);
        const V ny = select(noCollision, select(cutoff, ncy, nly), nxy);
        const V nz = select(noCollision, select(cutoff, ncz, nlz), nxz);
        const V k = select(noCollision, select(cutoff, kC, kL), kX);

        (velX + half * (k * nx)).store(out.pointX + i);
        (velY + half * (k * ny)).store(out.pointY + i);
        (velZ + half * (k * nz)).store(out.pointZ + i);
        nx.store(out.normalX + i);
        ny.store(out.normalY + i);
        nz.store(out.normalZ + i);
    }
}

inline cyvekyr::simd::KernelTable makeTable(cyvekyr::SimdLevel level) {
    cyvekyr::simd::KernelTable t;
    t.level = level;
    t.lanes = V::W;
    t.squaredDistances = &kernelSquaredDistances<>;
    t.orcaLines2D = &kernelOrcaLines2D<>;
    t.orcaPlanes3D = &kernelOrcaPlanes3D<>;
    return t;
}
