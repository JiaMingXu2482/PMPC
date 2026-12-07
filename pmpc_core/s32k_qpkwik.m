function [x,status,iA] = s32k_qpkwik(H,f,Ac_neg,b_neg,iA0,maxIter,cTolVal) %#codegen
%S32K_QPKWIK  Zero-copy single-precision Goldfarb-Idnani active-set QP solver.
%   Minimizes 0.5*x'*H*x + f'*x subject to Ac_neg*x >= b_neg (i.e. -A*x >= -b).
%   Caller passes Ac_neg = -A and b_neg = -b in-place (static Aqp_buf), so NO
%   15.2 KB float b_A[3800] copy is allocated on the stack.
n = coder.const(size(H,1));
m = coder.const(size(Ac_neg,1));
x = zeros(n,1,'single');
iA = logical(iA0(:));
status = int32(1);

% 1. Cholesky H = L*L' and Linv = L \ I, Hinv = Linv'*Linv
[L,notPD] = chol(H,'lower');
if notPD ~= 0
    status = int32(-2);
    return;
end
Linv = zeros(n,n,'single');
for j = 1:n
    Linv(j,j) = single(1) / L(j,j);
    for i = (j+1):n
        s = single(0);
        for k = j:(i-1)
            s = s - L(i,k)*Linv(k,j);
        end
        Linv(i,j) = s / L(i,i);
    end
end
Hinv = Linv' * Linv;

lam = zeros(m,1,'single');
cTol = ones(m,1,'single');
cTolComputed = false;
iC = zeros(m,1,'int32');
nA = int32(0);
for i = 1:m
    if iA(i)
        nA = nA + 1;
        iC(nA) = int32(i);
    end
end

RLinv = zeros(n,n,'single');
D = zeros(n,n,'single');
H_k = zeros(n,n,'single');
U = zeros(n,n,'single');
r = zeros(n,1,'single');
z = zeros(n,1,'single');

% 2. Warm-start dual-feasibility restoration loop
if nA > 0
    Rhs = [f; zeros(n,1,'single')];
    Opt = zeros(2*n,1,'single');
    maxDrop = max(int32(5), int32(round(single(0.3)*single(nA))));
    coldReset = false;
    dualFeasible = false;
    while (~dualFeasible) && (nA > 0) && (status <= maxIter)
        [okF,RLinv,D,H_k] = kwik_factor(Ac_neg,iC,nA,Linv,RLinv,D,H_k);
        if ~okF
            if coldReset
                status = int32(-2);
                return;
            else
                nA = int32(0); iA(:) = false; iC(:) = 0; coldReset = true;
            end
        else
            for j = 1:nA
                Rhs(n+j) = b_neg(iC(j));
                for i = j:nA
                    s = single(0);
                    for k = 1:nA
                        s = s + RLinv(i,k)*RLinv(j,k);
                    end
                    U(i,j) = s; U(j,i) = s;
                end
            end
            for i = 1:n
                s = single(0);
                for k = 1:n, s = s + H_k(i,k)*Rhs(k); end
                for k = 1:nA, s = s + D(i,k)*Rhs(n+k); end
                Opt(i) = s;
            end
            cMin = single(-1e-12);
            kDrop = int32(0);
            for i = 1:nA
                s = single(0);
                for k = 1:n, s = s + D(k,i)*Rhs(k); end
                for k = 1:nA, s = s + U(i,k)*Rhs(n+k); end
                Opt(n+i) = s;
                lam(iC(i)) = s;
                if s < cMin
                    cMin = s; kDrop = i;
                end
            end
            if kDrop <= 0
                dualFeasible = true;
                x = Opt(1:n);
            else
                status = status + 1;
                if status > maxDrop
                    nA = int32(0); iA(:) = false; iC(:) = 0; coldReset = true;
                else
                    lam(iC(kDrop)) = single(0);
                    [iA,nA,iC] = drop_constraint(kDrop,iA,nA,iC);
                end
            end
        end
    end
    if nA <= 0
        lam(:) = single(0);
        x = -Hinv * f;
    end
else
    x = -Hinv * f;
end

% 3. Primal active-set loop
Xnorm0 = norm(x);
while status <= maxIter
    cMin = -cTolVal;
    kNext = int32(0);
    for i = 1:m
        if ~cTolComputed
            rowMax = single(0);
            for k = 1:n
                v = abs(Ac_neg(i,k)*x(k));
                if v > rowMax, rowMax = v; end
            end
            if rowMax > cTol(i), cTol(i) = rowMax; end
        end
        if ~iA(i)
            ax = single(0);
            for k = 1:n, ax = ax + Ac_neg(i,k)*x(k); end
            cVal = (ax - b_neg(i)) / cTol(i);
            if cVal < cMin
                cMin = cVal; kNext = int32(i);
            end
        end
    end
    cTolComputed = true;
    if kNext <= 0
        return;
    end
    if status == maxIter
        status = int32(0);
        return;
    end
    while (kNext > 0) && (status <= maxIter)
        if nA == 0
            for i = 1:n
                s = single(0);
                for k = 1:n, s = s + Hinv(i,k)*Ac_neg(kNext,k); end
                z(i) = s;
            end
        else
            [okF,RLinv,D,H_k] = kwik_factor(Ac_neg,iC,nA,Linv,RLinv,D,H_k);
            if ~okF
                status = int32(-2);
                return;
            end
            for i = 1:n
                s = single(0);
                for k = 1:n, s = s - H_k(i,k)*Ac_neg(kNext,k); end
                z(i) = s;
            end
            for j = 1:nA
                s = single(0);
                for k = 1:n, s = s + Ac_neg(kNext,k)*D(k,j); end
                r(j) = s;
            end
        end
        kDrop = int32(0);
        t1 = single(0);
        isT1Inf = true;
        if nA > 0
            rMin = single(0);
            for j = 1:nA
                if r(j) > single(1e-12)
                    ratio = lam(iC(j)) / r(j);
                    if (kDrop == 0) || (ratio < rMin)
                        rMin = ratio; kDrop = j;
                    end
                end
            end
            if kDrop > 0
                t1 = rMin; isT1Inf = false;
            end
        end
        zTa = single(0);
        for k = 1:n, zTa = zTa + z(k)*Ac_neg(kNext,k); end
        if zTa <= single(0)
            t2 = single(0); isT2Inf = true;
        else
            ax = single(0);
            for k = 1:n, ax = ax + Ac_neg(kNext,k)*x(k); end
            t2 = (b_neg(kNext) - ax) / zTa;
            isT2Inf = false;
        end
        if isT1Inf && isT2Inf
            status = int32(-1);
            return;
        end
        if isT2Inf
            tStep = t1;
        elseif isT1Inf
            tStep = t2;
        elseif t1 < t2
            tStep = t1;
        else
            tStep = t2;
        end
        for j = 1:nA
            idx = iC(j);
            lam(idx) = max(single(0), lam(idx) - tStep*r(j));
        end
        lam(kNext) = lam(kNext) + tStep;
        if (~isT1Inf) && (abs(tStep - t1) < single(1.1920929e-7))
            [iA,nA,iC] = drop_constraint(kDrop,iA,nA,iC);
        end
        if ~isT2Inf
            x = x + tStep * z;
            if abs(tStep - t2) < single(1.1920929e-7)
                if nA == n
                    status = int32(-1);
                    return;
                end
                nA = nA + 1;
                iC(nA) = kNext;
                ii = nA;
                while (ii > 1) && (iC(ii) < iC(ii-1))
                    tmp = iC(ii-1); iC(ii-1) = iC(ii); iC(ii) = tmp;
                    ii = ii - 1;
                end
                iA(kNext) = true;
                kNext = int32(0);
            end
        end
        status = status + 1;
    end
    xn = norm(x);
    if abs(xn - Xnorm0) > single(1e-3)
        Xnorm0 = xn;
        for k = 1:m, cTol(k) = max(abs(b_neg(k)), single(1)); end
        cTolComputed = false;
    end
end
end

function [ok,RLinv,D,H] = kwik_factor(Ac_neg,iC,nA,Linv,RLinv,D,H) %#codegen
n = size(Linv,1);
ok = true;
RLinv(:,:) = single(0);
for j = 1:nA
    row = iC(j);
    for i = 1:n
        s = single(0);
        for k = 1:n
            s = s + Linv(i,k)*Ac_neg(row,k);
        end
        RLinv(i,j) = s;
    end
end
[Q,R] = qr(RLinv);
for j = 1:nA
    if abs(R(j,j)) < single(1e-12)
        ok = false;
        return;
    end
end
TL = Linv' * Q;
RLinv(:,:) = single(0);
for j = nA:-1:1
    RLinv(j,j) = single(1) / R(j,j);
    for i = (j+1):nA
        s = single(0);
        for k = (j+1):i
            s = s - R(j,k)*RLinv(k,i);
        end
        RLinv(j,i) = s / R(j,j);
    end
end
for i = 1:n
    for j = 1:n
        s = single(0);
        for k = (nA+1):n
            s = s + TL(i,k)*TL(j,k);
        end
        H(i,j) = -s;
    end
end
for i = 1:n
    for j = 1:nA
        s = single(0);
        for k = j:nA
            s = s + TL(i,k)*RLinv(j,k);
        end
        D(i,j) = s;
    end
end
end

function [iA,nA,iC] = drop_constraint(kDrop,iA,nA,iC) %#codegen
if kDrop > 0
    iA(iC(kDrop)) = false;
    for i = kDrop:(nA-1)
        iC(i) = iC(i+1);
    end
    iC(nA) = int32(0);
    nA = nA - 1;
end
end
