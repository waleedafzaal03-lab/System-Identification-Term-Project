function reproduce_nanodrone_predictions(dataDir)
% Recompute the paper's prediction figures and Table 6 from released forecasts.
% Run reproduce_nanodrone_predictions or pass the nanodrone_data_v1 folder.
% Base MATLAB R2022b or later. Downloads are cached next to this file.
root = fileparts(mfilename('fullpath'));
if nargin < 1
    dataDir = fullfile(root, 'nanodrone_data_v1');
end
cache = fullfile(root, 'prediction_cache');
out = fullfile(root, 'matlab_output');
if ~isfolder(cache), mkdir(cache); end
if ~isfolder(out), mkdir(out); end
if ~isfolder(dataDir), mkdir(dataDir); end
rawURL = 'https://github.com/idsia-robotics/nanodrone-sysid-benchmark/releases/download/v1.0/data.zip';
runs = fullfile(string(dataDir),"test","melon_20251017_run"+string((1:3)')+".csv");
if ~all(isfile(runs))
    archive = fullfile(cache,'data.zip');
    fetchFile(rawURL,archive,13419786);
    unzip(archive,dataDir);
end
commit = '2d921b57d166fe2debe08a5d39bd07297c5abc39';
baseURL = ['https://media.githubusercontent.com/media/idsia-robotics/' ...
           'nanodrone-sysid-benchmark/' commit '/out/predictions/'];
folders = ["baseline_model_multistep","physics_model_multistep", ...
    "mlp_random_square_chirp_model_multistep","hybrid_random_square_chirp_model_multistep", ...
    "lstm_random_square_chirp_model_multistep"];
bytes = [133560074,133223268,133878003,133716024,133789216];
names = ["Naive","Physics","Residual MLP","Physics + residual","LSTM"];
state = ["x","y","z","vx","vy","vz","rx","ry","rz","wx","wy","wz"];
quantity = ["Position","Linear velocity","Orientation","Angular velocity"];
units = ["m","m/s","rad","rad/s"];
H = 50;
% Map every forecast origin to the corresponding sample in the raw data.
raw = []; motors = [];
startRow = [];
for k = 1:numel(runs)
    F = readtable(runs(k));
    q = F{:,{'qx','qy','qz','qw'}};
    q = q ./ vecnorm(q,2,2);
    q(q(:,4)<0,:) = -q(q(:,4)<0,:);
    vNorm = vecnorm(q(:,1:3),2,2);
    factor = 2*ones(size(vNorm));
    nz = vNorm>0;
    factor(nz) = 2*atan2(vNorm(nz),q(nz,4))./vNorm(nz);
    current = [F{:,{'x','y','z','vx','vy','vz'}}, q(:,1:3).*factor, F{:,{'wx','wy','wz'}}];
    startRow = [startRow; size(raw,1)+(1:height(F)-H)']; %#ok<AGROW>
    raw = [raw; current]; %#ok<AGROW>
    motors = [motors; F{:,{'m1_rads','m2_rads','m3_rads','m4_rads'}}]; %#ok<AGROW>
    if k==1
        % MATLAB indices are one-based. The recorded sample at t=0 has index 1.
        target = find(F.t>=20-1e-8 & F.t<=25+1e-8);
        tPlot = F.t(target);
        firstFlightTruth = current(target,:);
    end
end
reference = zeros(5,H,4);
within = zeros(5,H,4);
traces = zeros(numel(target),12,6);
traces(:,:,1) = displayState(firstFlightTruth);
for m = 1:numel(names)
    file = fullfile(cache,folders(m)+".csv");
    fetchFile(baseURL + folders(m) + "/melon_multistep.csv",file,bytes(m));
    P = readtable(file);
    truthOneStep = P{:,cellstr(state)};
    assert(height(P)==numel(startRow),'Window count differs from the release.');
    cols = [1:6,10:12];
    assert(max(abs(truthOneStep(:,cols)-raw(startRow+1,cols)),[],'all')<1e-5, ...
        'Forecast rows do not align with the raw flights.');
    if m==2
        pos=raw(startRow,1:3); vel=raw(startRow,4:6);
        qPhys=rotQuat(raw(startRow,7:9)); omega=raw(startRow,10:12);
        physCheck=zeros(H,5);
    end
    for h = 1:H
        prediction = P{:,cellstr(state+"_pred_h"+string(h))};
        % Repository comparison shifts the exported one-step truth column
        % across the concatenated file, exactly as its scoring script does.
        n = height(P)-h+1;
        reference(m,h,:) = reshape(errors(truthOneStep(h:end,:), ...
                                          prediction(1:n,:),false),1,1,4);
        % Flight-aware comparison takes each target from its own raw flight.
        if m==1
            independent = raw(startRow,:);
            assert(max(abs(prediction(:,cols)-independent(:,cols)),[],'all')<1e-5, ...
                'Archived naive forecasts differ from the measured initial states.');
            within(m,h,:) = reshape(errors(raw(startRow+h,:),independent,true),1,1,4);
        else
            within(m,h,:) = reshape(errors(raw(startRow+h,:),prediction,true),1,1,4);
        end
        if m==2
            [pos,vel,qPhys]=physicsStep(pos,vel,qPhys,omega,motors(startRow+h-1,:));
            dRot=quatAngle(qPhys,rotQuat(prediction(:,7:9)),true);
            physCheck(h,:)=[h,max(vecnorm(pos-prediction(:,1:3),2,2)), ...
                max(vecnorm(vel-prediction(:,4:6),2,2)),max(dRot), ...
                max(vecnorm(omega-prediction(:,10:12),2,2))];
        end
        if h==H
            traces(:,:,m+1) = displayState(prediction(target-H,:));
        end
    end
    fprintf('Evaluated %s over %d windows.\n', names(m),height(P));
    clear P
end

writetable(array2table(physCheck,'VariableNames',{'Horizon', ...
    'Maximum_position_difference_m','Maximum_velocity_difference_m_s', ...
    'Maximum_orientation_difference_rad','Maximum_angular_velocity_difference_rad_s'}), ...
    fullfile(out,'Physics_rollout_check.csv'));

% Published reference values, Table 6 of arXiv:2512.14450v1.
paper = [
 .0143 .1430 .6797 17.7878 .0329 .3182 1.4749 38.9241 .0071 .0692 .3041 8.2138 .0796 .3596 .8837 29.0866
 .0013 .0126 .1269 2.3223 .0080 .0570 .5781 10.6232 .0011 .0205 .2544 5.1013 .0796 .3596 .8837 29.0866
 .0032 .0305 .1712 4.0519 .0116 .0890 .5720 12.5809 .0022 .0331 .2268 6.0591 .1138 .5949 .9005 35.5735
 .0016 .0166 .1119 2.3625 .0092 .0613 .5556 10.4033 .0027 .0376 .2306 6.1534 .0912 .4880 .5979 28.9873
 .0079 .0390 .2572 5.9711 .0247 .1175 .7407 16.7207 .0066 .0372 .2325 5.6525 .1021 .4292 1.2407 35.8353];
summary = cell(80,8);
curves = cell(1000,6);
hLabels = ["1","10","50","sum_1_to_50"];
r = 0; c = 0;
for m=1:5
    for g=1:4
        a = reference(m,:,g); b = within(m,:,g);
        a4 = [a([1 10 50]),sum(a)]; b4 = [b([1 10 50]),sum(b)];
        for j=1:4
            r=r+1; original = paper(m,4*(g-1)+j);
            summary(r,:)={names(m),quantity(g),units(g),hLabels(j),original,a4(j),a4(j)-original,b4(j)};
        end
        for h=1:H
            c=c+1;
            curves(c,:)={names(m),h,quantity(g),units(g),a(h),b(h)};
        end
    end
end
T=cell2table(summary,'VariableNames',{'Model','Quantity','Unit','Horizon','Paper', ...
    'Repository_scoring','Difference_from_paper','Within_flight_scoring'});
writetable(T,fullfile(out,'Table6_comparison.csv'));
C=cell2table(curves,'VariableNames',{'Model','Horizon','Quantity','Unit','Repository_scoring','Within_flight_scoring'});
writetable(C,fullfile(out,'Figure8_horizon_errors.csv'));
fprintf('Table 6 entries matching at four decimals: %d / 80\n',sum(abs(T.Difference_from_paper)<0.00005));

colors = [.45 .45 .45; .08 .32 .63; .79 .34 .06; .52 .15 .56; .03 .47 .39];
styles = {'--','-','-.','-','--'};
fig=figure('Color','w','Position',[70 70 1000 660]);
tile=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
for g=1:4
    ax=nexttile(tile); hold(ax,'on');
    for m=1:5
        plot(ax,1:H,reference(m,:,g),styles{m},'Color',colors(m,:),'LineWidth',1.7);
    end
    grid(ax,'on'); title(ax,quantity(g)); xlabel(ax,'Prediction horizon (steps)');
    ylabel(ax,"Mean error ("+units(g)+")"); xlim(ax,[1 H]);
end
lg=legend(ax,cellstr(names),'Orientation','horizontal'); lg.Layout.Tile='south';
title(tile,'Figure 8 reproduction | Error versus prediction horizon');
exportgraphics(fig,fullfile(out,'Figure8_horizon_errors.pdf'),'ContentType','vector');

fig=figure('Color','w','Position',[80 65 1100 790]);
tile=tiledlayout(fig,4,3,'TileSpacing','compact','Padding','compact');
labels=["x (m)","y (m)","z (m)","Roll (rad)","Pitch (rad)","Yaw (rad)", ...
        "v_x (m/s)","v_y (m/s)","v_z (m/s)","\omega_x (rad/s)","\omega_y (rad/s)","\omega_z (rad/s)"];
order=[1:3 7:9 4:6 10:12];
for k=1:12
    ax=nexttile(tile); hold(ax,'on');
    for m=1:5
        % Centered 20-sample mean for display only (10 previous, 9 following).
        y=movmean(traces(:,order(k),m+1),[10 9]);
        lines(m)=plot(ax,tPlot,y,styles{m},'Color',colors(m,:),'LineWidth',1.1); %#ok<AGROW>
    end
    gt=plot(ax,tPlot,movmean(traces(:,order(k),1),[10 9]),'k:','LineWidth',1.7);
    ylabel(ax,labels(k)); xlim(ax,[20 25]); grid(ax,'on');
    if k>=10, xlabel(ax,'Target time (s)'); end
end
lg=legend(ax,[gt lines],cellstr(["Flight measurement" names]),'Orientation','horizontal');
lg.Layout.Tile='south';
title(tile,'Figure 9 reproduction | Melon run 1, 50-step forecasts');
exportgraphics(fig,fullfile(out,'Figure9_Melon_run1.pdf'),'ContentType','vector');
fprintf('Report files saved in %s\n',out);
end

function fetchFile(url,path,expectedSize)
info=dir(path);
if ~isempty(info) && info.bytes==expectedSize, return; end
fprintf('Downloading %s\n',url);
temp=string(tempname(fileparts(path)))+".partial";
cleanup=onCleanup(@()removePartial(temp));
websave(temp,url,weboptions('Timeout',180,'ContentType','binary'));
info=dir(temp);
assert(info.bytes==expectedSize,'Incomplete download of %s.',url);
[ok,msg]=movefile(temp,path,'f'); assert(ok,'%s',msg);
clear cleanup
end

function removePartial(path)
if isfile(path), delete(path); end
end

function q=rotQuat(r)
angle=vecnorm(r,2,2);
scale=0.5*ones(size(angle));
nz=angle>0;
scale(nz)=sin(angle(nz)/2)./angle(nz);
q=[r.*scale,cos(angle/2)];
end

function E=errors(measured,predicted,shortest)
q=rotQuat(measured(:,7:9)); p=rotQuat(predicted(:,7:9));
angle=quatAngle(q,p,shortest);
d=predicted-measured;
E=[mean(vecnorm(d(:,1:3),2,2)),mean(vecnorm(d(:,4:6),2,2)), ...
   mean(angle),mean(vecnorm(d(:,10:12),2,2))];
end

function s=displayState(s)
q=rotQuat(s(:,7:9)); x=q(:,1); y=q(:,2); z=q(:,3); w=q(:,4);
s(:,7)=atan2(2*(w.*x+y.*z),1-2*(x.^2+y.^2));
s(:,8)=asin(max(-1,min(1,2*(w.*y-z.*x))));
s(:,9)=atan2(2*(w.*z+x.*y),1-2*(y.^2+z.^2));
end

function angle=quatAngle(q,p,shortest)
v=q(:,4).*p(:,1:3)-p(:,4).*q(:,1:3)-cross(q(:,1:3),p(:,1:3),2);
w=sum(q.*p,2);
if shortest, w=abs(w); end
angle=2*atan2(vecnorm(v,2,2),w);
end

function [pos,vel,q]=physicsStep(pos,vel,q,omega,motors)
% Fixed angular velocity. Each RK4 stage uses a normalized quaternion.
dt=.01; mass=.045; g=9.81; kF=3.72e-8;
aThrust=max(0,min(2*g,kF*sum(motors.^2,2)/mass));
k1=qDerivative(q,omega);
q2=q+dt*k1/2; q2=q2./vecnorm(q2,2,2);
k2=qDerivative(q2,omega);
q3=q+dt*k2/2; q3=q3./vecnorm(q3,2,2);
k3=qDerivative(q3,omega);
q4=q+dt*k3; q4=q4./vecnorm(q4,2,2);
k4=qDerivative(q4,omega);
a1=accel(q,aThrust); a2=accel(q2,aThrust);
a3=accel(q3,aThrust); a4=accel(q4,aThrust);
pos=pos+dt*vel+(dt^2/6)*(a1+a2+a3);
vel=vel+(dt/6)*(a1+2*a2+2*a3+a4);
q=q+(dt/6)*(k1+2*k2+2*k3+k4); q=q./vecnorm(q,2,2);
end

function dq=qDerivative(q,omega)
dq=.5*[q(:,4).*omega+cross(q(:,1:3),omega,2),-sum(q(:,1:3).*omega,2)];
end

function a=accel(q,aThrust)
x=q(:,1); y=q(:,2); z=q(:,3); w=q(:,4);
worldZ=[2*(x.*z+w.*y),2*(y.*z-w.*x),1-2*(x.^2+y.^2)];
a=worldZ.*aThrust-[0 0 9.81];
end
