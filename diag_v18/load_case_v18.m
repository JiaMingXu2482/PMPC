function C = load_case_v18(caseSpec)
%LOAD_CASE_V18  Load controller log D/t and the selected CarSim .vs/.vsb channels.
%   CarSim .vs is JSON; .vsb is little-endian float32 after a 24-byte header.
%   All returned signals are SI and use the signs of the controller log:
%   LTR is left-minus-right; CarSim's LTR is negated. No truth value is
%   fabricated: missing required channels raise an error with the exact list.

matFile = caseSpec.v17_mat;
S = load(matFile);
if ~isfield(S,'D') || ~isfield(S,'t')
    error('MAT_MISSING_D_OR_T: %s',matFile);
end
D = double(S.D); t = double(S.t(:));
if size(D,1) ~= 27
    D = D.';
end
assert(size(D,1)==27,'D_SHAPE_BAD: %s',matFile);

vsFile = replace_extension(matFile,'.vs');
vsbFile = replace_extension(matFile,'.vsb');
if ~isfile(vsFile) || ~isfile(vsbFile)
    error('VS_MISSING: %s / %s',vsFile,vsbFile);
end

% ---- .vs header ---------------------------------------------------------
hdr = jsondecode(fileread(vsFile));
g = hdr.VsChannelGroup;
ch = g.Channels;
if iscell(ch), ch = [ch{:}]; end
names = cell(numel(ch),1);
units = cell(numel(ch),1);
for i = 1:numel(ch)
    al = ch(i).NameAliases;
    if iscell(al), names{i} = al{1}; else, names{i} = al; end
    if isfield(ch(i),'Units'), units{i} = ch(i).Units; else, units{i} = ''; end
end
names = string(names); units = string(units);

% ---- .vsb samples -------------------------------------------------------
nch = numel(names);
fid = fopen(vsbFile,'r','ieee-le');
if fid < 0, error('VSB_OPEN_FAIL: %s',vsbFile); end
fseek(fid,24,'bof');
a = fread(fid,inf,'float32=>double');
fclose(fid);
m = floor(numel(a)/nch);
M = reshape(a(1:m*nch),nch,m).';

required = ["T_Record","Vx","Vy","AVz","Roll","LTR", ...
    "Steer_L1","Steer_R1","Steer_SW","Beta","Ax","Ay", ...
    "Fz_L1","Fz_L2","Fz_R1","Fz_R2", ...
    "Fy_L1","Fy_L2","Fy_R1","Fy_R2", ...
    "Fx_L1","Fx_L2","Fx_R1","Fx_R2", ...
    "Alpha_L1","Alpha_L2","Alpha_R1","Alpha_R2"];
idxMap = containers.Map('KeyType','char','ValueType','double');
for i = 1:numel(names), idxMap(char(names(i))) = i; end
missing = strings(0,1);
for k = 1:numel(required)
    if ~isKey(idxMap,char(required(k))), missing(end+1,1) = required(k); end %#ok<AGROW>
end
if ~isempty(missing)
    error('CARSIM_CHANNELS_MISSING: %s',strjoin(missing,', '));
end

ts = M(:,idxMap('T_Record'));
C = struct();
C.case = caseSpec;
C.mat_file = matFile;
C.vs_file = vsFile;
C.vsb_file = vsbFile;
C.D = D; C.t = t;
C.vs_names = names; C.vs_units = units;
C.vs_nch = nch; C.vs_n = m; C.vs_dt = g.XStep;
C.vs_duration = m*g.XStep;
C.missing = missing;
C.dataset = g.Dataset;

% ---- native channel values (CarSim signs) ------------------------------
val = @(nm) M(:,idxMap(char(nm))).';
C.cs.t = ts.';
C.cs.Vx_kmh = val('Vx'); C.cs.Vx = val('Vx')/3.6;
C.cs.Vy_kmh = val('Vy'); C.cs.Vy = val('Vy')/3.6;
C.cs.r = deg2rad(val('AVz'));
C.cs.phi = deg2rad(val('Roll'));
C.cs.LTR_right = val('LTR');
C.cs.LTR = -val('LTR');                 % controller log: left-positive
C.cs.steer_L = deg2rad(val('Steer_L1'));
C.cs.steer_R = deg2rad(val('Steer_R1'));
C.cs.delta = 0.5*(C.cs.steer_L + C.cs.steer_R);
C.cs.SW = val('Steer_SW');
C.cs.beta = deg2rad(val('Beta'));
C.cs.Ax_g = val('Ax'); C.cs.Ay_g = val('Ay');
C.cs.ax = C.cs.Ax_g*9.807;
C.cs.ay = C.cs.Ay_g*9.807;
C.cs.Fz = [val('Fz_L1');val('Fz_L2');val('Fz_R1');val('Fz_R2')];
C.cs.Fy = [val('Fy_L1');val('Fy_L2');val('Fy_R1');val('Fy_R2')];
C.cs.Fx = [val('Fx_L1');val('Fx_L2');val('Fx_R1');val('Fx_R2')];
C.cs.alpha = deg2rad([val('Alpha_L1');val('Alpha_L2');val('Alpha_R1');val('Alpha_R2')]);

% ---- interpolation onto the 100 Hz controller clock ---------------------
% For truth comparisons at native common timestamps use C.common below.
q = min(max(t,ts(1)),ts(end));
C.on.t = t;
C.on.Vx = interp1(ts,C.cs.Vx,q,'linear');
C.on.Vy = interp1(ts,C.cs.Vy,q,'linear');
C.on.r = interp1(ts,C.cs.r,q,'linear');
C.on.phi = interp1(ts,C.cs.phi,q,'linear');
C.on.LTR = interp1(ts,C.cs.LTR,q,'linear');
C.on.delta = interp1(ts,C.cs.delta,q,'linear');
C.on.beta = interp1(ts,C.cs.beta,q,'linear');
C.on.ax = interp1(ts,C.cs.ax,q,'linear');
C.on.ay = interp1(ts,C.cs.ay,q,'linear');
C.on.Fz = interp1(ts,C.cs.Fz.',q,'linear').';
C.on.Fy = interp1(ts,C.cs.Fy.',q,'linear').';
C.on.Fx = interp1(ts,C.cs.Fx.',q,'linear').';
C.on.alpha = interp1(ts,C.cs.alpha.',q,'linear').';

% ---- exact common timestamps -------------------------------------------
[~,iD,iCs] = intersect(round(t*1e6),round(ts*1e6));
[~,ord] = sort(iD); iD = iD(ord); iCs = iCs(ord);
C.common.idx_D = iD(:);
C.common.idx_cs = iCs(:);
C.common.t = t(iD);
C.common.Vx = C.cs.Vx(iCs).';
C.common.r = C.cs.r(iCs).';
C.common.phi = C.cs.phi(iCs).';
C.common.LTR = C.cs.LTR(iCs).';
C.common.LTR_right = C.cs.LTR_right(iCs).';
end

function p = replace_extension(p,ext)
[d,n,~] = fileparts(p);
p = fullfile(d,[n ext]);
end
