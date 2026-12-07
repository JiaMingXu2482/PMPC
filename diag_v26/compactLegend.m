function [lg,n,loc] = compactLegend(f,ax,handles,labels,loc,st,tag,insetCM,lockLoc)
% Zhang-2023 compact vector legend drawn as a small axes (no native legend).
% st: fs,row,rowS,padY,padL,padR,tok,gap,patch (pt); all geometry in cm.
% insetCM: optional safety margin (cm) added around the box for overlay tests.
pt2cm = 2.54/72;
interp = 'tex';
labels = labels(:).';
if nargin < 7, tag = 'legend'; end
if nargin < 8, insetCM = 0; end
if nargin < 9, lockLoc = false; end

if ~isfield(st,'ncols'), st.ncols=1; end
if ~isfield(st,'colGap'), st.colGap=3.0; end
maxW = 0;
tax = axes('Parent',f,'Units','centimeters','Position',[0 0 6 1], ...
    'Visible','off','XLim',[0 6],'YLim',[0 1]);
for k = 1:numel(labels)
    t = text(tax,0.1,0.5,labels{k},'FontName','Times New Roman', ...
        'FontSize',st.fs,'Interpreter',interp);
    e = get(t,'Extent'); delete(t);
    maxW = max(maxW,e(3));
end

row = st.row;
if isfield(st,'rowS') && ~isempty(st.rowS) && any(cellfun(@(s) any(ismember(s,'_^')),labels))
    row = st.rowS;
end
ncol=st.ncols; nrow=ceil(numel(labels)/ncol);
colW=zeros(1,ncol);
for c=1:ncol
    ids=c:ncol:numel(labels);
    for k=ids
        t=text(tax,0.1,0.5,labels{k},'FontName','Times New Roman','FontSize',st.fs,'Interpreter',interp);
        e=get(t,'Extent'); delete(t); colW(c)=max(colW(c),e(3));
    end
end
delete(tax);
W=(st.padL+st.padR+ncol*(st.tok+st.gap)+(ncol-1)*st.colGap)*pt2cm + sum(colW);
H=(2*st.padY + nrow*row)*pt2cm;

st.colW=colW; st.nrow=nrow;
ax.Units = 'centimeters'; ap = get(ax,'Position');
lg = axes('Parent',f,'Units','centimeters','Position',[ap(1) ap(2) W H]);
drawLegend(lg,W,H,handles,labels,st,row,interp,pt2cm);
place(lg,ap,loc,W,H);
n = overlapCount(ax,lg,insetCM);
if n>0 && ~lockLoc
    order = {'northwest','northeast','southwest','southeast'};
    bestLoc = loc; bestN = n;
    for k = 1:numel(order)
        if strcmpi(order{k},loc), continue; end
        place(lg,ap,order{k},W,H); drawnow;
        nn = overlapCount(ax,lg,insetCM);
        if nn < bestN, bestN = nn; bestLoc = order{k}; end
        if nn == 0, break; end
    end
    loc = bestLoc; n = bestN;
    place(lg,ap,loc,W,H);
end
uistack(lg,'top'); drawnow;
fprintf('LEGEND %-24s %-10s overlap_count=%d\n',tag,upper(loc),n);
end

function drawLegend(lg,W,H,handles,labels,st,row,interp,pt2cm)
hold(lg,'on');
set(lg,'XLim',[0 W],'YLim',[0 H],'Box','on','Color','w', ...
    'XColor',[0.15 0.15 0.15],'YColor',[0.15 0.15 0.15], ...
    'LineWidth',0.40,'XTick',[],'YTick',[],'Layer','top');
ncol=st.ncols;
xs=zeros(1,ncol); xc=st.padL*pt2cm;
for c=1:ncol
    xs(c)=xc;
    xc=xc+(st.tok+st.gap)*pt2cm+st.colW(c)+st.colGap*pt2cm;
end
for k = 1:numel(handles)
    r0=floor((k-1)/ncol); c0=mod(k-1,ncol)+1;
    yc = H - (st.padY + (r0+0.5)*row)*pt2cm;
    x1 = xs(c0); x2 = x1 + st.tok*pt2cm;
    h = handles(k);
    if isa(h,'matlab.graphics.chart.primitive.Line') || isa(h,'matlab.graphics.chart.decoration.ConstantLine')
        drawSwatch(lg,x1,x2,yc,h);
    else
        fc = get(h,'FaceColor'); if ~isnumeric(fc), fc=[0.835 0.886 0.941]; end
        rectangle(lg,'Position',[x1,yc-st.patch*pt2cm/2,x2-x1,st.patch*pt2cm], ...
            'FaceColor',fc,'EdgeColor','none');
    end
    text(lg,x2+st.gap*pt2cm,yc,labels{k}, ...
        'FontName','Times New Roman','FontSize',st.fs,'Interpreter',interp, ...
        'VerticalAlignment','middle','HorizontalAlignment','left','Color','k');
end
end

function drawSwatch(lg,x1,x2,yc,h)
% Fixed, width-independent swatch geometry: identical in half and full.
L = x2 - x1;
ls = h.LineStyle;
if strcmp(ls,'-')
    seg = [0 1];
elseif strcmp(ls,'--')
    seg = [0 0.26; 0.37 0.63; 0.74 1.00];
elseif strcmp(ls,'-.')
    seg = [0 0.33; 0.43 0.57; 0.67 1.00];
elseif strcmp(ls,':')
    seg = [0.06 0.14; 0.27 0.35; 0.48 0.56; 0.69 0.77; 0.90 0.98];
else
    seg = [0 1];
end
for q = 1:size(seg,1)
    plot(lg,x1+seg(q,:)*L,[yc yc],'Color',h.Color,'LineStyle','-', ...
        'LineWidth',h.LineWidth,'UserData','legend_swatch');
end
end

function place(lg,ap,loc,W,H)
switch lower(loc)
    case 'northwest', p=[ap(1), ap(2)+ap(4)-H, W, H];
    case 'northeast', p=[ap(1)+ap(3)-W, ap(2)+ap(4)-H, W, H];
    case 'southwest', p=[ap(1), ap(2), W, H];
    case 'southeast', p=[ap(1)+ap(3)-W, ap(2), W, H];
    case 'north',  p=[ap(1)+(ap(3)-W)/2, ap(2)+ap(4)-H, W, H];
    case 'south',  p=[ap(1)+(ap(3)-W)/2, ap(2), W, H];
    case 'east',   p=[ap(1)+ap(3)-W, ap(2)+(ap(4)-H)/2, W, H];
    case 'west',   p=[ap(1), ap(2)+(ap(4)-H)/2, W, H];
    case 'center', p=[ap(1)+(ap(3)-W)/2, ap(2)+(ap(4)-H)/2, W, H];
end
set(lg,'Position',p);
end

function n=overlapCount(ax,lg,insetCM)
% Vertex count (legacy) PLUS segment crossing: a polyline can cross the
% legend rectangle with no vertex inside it, which the vertex test misses.
% The tested rectangle is inflated by insetCM on every side.
if nargin<3, insetCM=0; end
ax.Units='centimeters'; ap=get(ax,'Position'); lp=get(lg,'Position');
lp=[lp(1)-insetCM lp(2)-insetCM lp(3)+2*insetCM lp(4)+2*insetCM];
xl=xlim(ax);
x0=xl(1)+(lp(1)-ap(1))/ap(3)*diff(xl); x1=xl(1)+(lp(1)+lp(3)-ap(1))/ap(3)*diff(xl);
yls=ax.YAxis(1).Limits;
if numel(ax.YAxis)>1, yls=[yls; ax.YAxis(2).Limits]; end
y0=zeros(1,size(yls,1)); y1=y0;
for q=1:size(yls,1)
    y0(q)=yls(q,1)+(lp(2)-ap(2))/ap(4)*diff(yls(q,:));
    y1(q)=yls(q,1)+(lp(2)+lp(4)-ap(2))/ap(4)*diff(yls(q,:));
end
n=0;
ls=findobj(ax,'Type','line');
for k=1:numel(ls)
    h=ls(k);
    if ~strcmp(get(h,'HandleVisibility'),'on'), continue; end
    x=get(h,'XData'); y=get(h,'YData');
    if ~isnumeric(x)||~isnumeric(y), continue; end
    frac=zeros(1,size(yls,1));
    for q=1:size(yls,1)
        frac(q)=mean(y>=yls(q,1) & y<=yls(q,2));
    end
    [~,qb]=max(frac-1e-9*abs(diff(yls,1,2)).');
    xx=x(:); yy=y(:);
    n=n+sum(xx>=x0 & xx<=x1 & yy>=y0(qb) & yy<=y1(qb));
    n=n+segmentHits(xx,yy,x0,x1,y0(qb),y1(qb));
end
bs=findobj(ax,'Type','bar');
for k=1:numel(bs)
    try
        xe=get(bs(k),'XEndPoints'); ye=get(bs(k),'YEndPoints');
    catch
        continue;
    end
    if isempty(xe), continue; end
    n=n+sum(xe>=x0 & xe<=x1 & max(0,ye)>=y0(1) & min(0,ye)<=y1(1));
end
end

function c=segmentHits(xx,yy,x0,x1,y0,y1)
% Count segments whose midpoint lies inside the rectangle while at least one
% endpoint is outside: the legend body covers that part of the curve.
c=0;
if numel(xx)<2, return; end
xm=(xx(1:end-1)+xx(2:end))/2; ym=(yy(1:end-1)+yy(2:end))/2;
miss=~(xx(1:end-1)>=x0 & xx(1:end-1)<=x1 & yy(1:end-1)>=y0 & yy(1:end-1)<=y1) | ...
     ~(xx(2:end)>=x0 & xx(2:end)<=x1 & yy(2:end)>=y0 & yy(2:end)<=y1);
c=sum(miss & xm>=x0 & xm<=x1 & ym>=y0 & ym<=y1);
end
