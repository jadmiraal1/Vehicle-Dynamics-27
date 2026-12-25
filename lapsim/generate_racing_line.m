function [s, kappa, x, y, prov] = generate_racing_line(track_name,width)
[s,kappa,x,y,prov] = load_track(track_name);
%S is the distance along the track
%Kappa is the curve radius
%XY are track vertex cord
%Prov is just another thing it passes on

%this didnt work so i commented it out.

%Find apexes
%Find enter and exit
%Apexes car is all the way on the inside
%Enter and Exit car is all the way on the Outside
%Interpolate between inside and outside as you go from entry to apex to
%exit
%Find new x y and s and kapa based on the offset
% in_corner = 0;
% local_max_curvature = 0; %the peak curvature in a corner used to find apex
% corners=[]; %all the corners in order
% corner=[]; %first number is entry. second is apex. third is exit
% for i=1:numel(s)
%     if in_corner
%         if kappa(i) > local_max_curvature
%             local_max_curvature = kappa(i);
%             corner(2) = i;
%         elseif kappa(i) < 0.02
%             corner(3) = i;
%             corners=[corners;corner];
%             in_corner = 0;
%         end
%     elseif kappa(i) > 0.03
%         in_corner = 1;
%         corner(1)=i;
%         corner(2)=i;
%         corner(3)=i;
%         local_max_curvature = kappa(i);
%     end
% end
% 
% 
% plot(x,y,"-",x(corners(:,1)),y(corners(:,1)),"o",x(corners(:,2)),y(corners(:,2)),"x",x(corners(:,3)),y(corners(:,3)),"o");
% axis equal;

%it is what it is i guess

length=numel(s);
angles=zeros(length,1);
angles(end)=atan2(y(end)-y(end-1),x(end)-x(end-1))+pi*0.5;
for i=1:length-1
    angles(i)=atan2(y(i+1)-y(i),x(i+1)-x(i))+pi*0.5;
end
deltax=cos(angles);
deltay=sin(angles);
kappa=zeros(length,1);
for i=2:length-1
    a = norm([x(i)-x(i-1),y(i)-y(i-1)]);
    b = norm([x(i+1)-x(i),y(i+1)-y(i)]);
    c = norm([x(i+1)-x(i-1),y(i+1)-y(i-1)]);
    ss = (a+b+c)*0.5;
    kappa(i) = ss*(ss-a)*(ss-b)*(ss-c)/(a*b*c)^2;
end
bestline = zeros(length,1);
bestx=x;
besty=y;
bestscore=100000;
tic
for generation = 1:length*100000
    if mod(generation,1000000) == 0
        toc
        disp(bestscore);
        tic
    end
    v = 3+mod(generation,length-4);

    offset = min(max(bestline(v) + rand()*0.0004-0.0002, -width), width);
    newx=x(v)+deltax(v)*offset;
    newy=y(v)+deltay(v)*offset;
    newkappa=kappa;

    a = norm([bestx(v-1)-bestx(v-2),besty(v-1)-besty(v-2)]);
    b = norm([newx-bestx(v-1),newy-besty(v-1)]);
    c = norm([newx-bestx(v-2),newy-besty(v-2)]);
    ss = (a+b+c)*0.5;
    newkappa(v-1) = ss*(ss-a)*(ss-b)*(ss-c)/(a*b*c)^2;

    a = norm([bestx(v-1)-bestx(v+1),besty(v-1)-besty(v+1)]);
    b = norm([newx-bestx(v-1),newy-besty(v-1)]);
    c = norm([newx-bestx(v+1),newy-besty(v+1)]);
    ss = (a+b+c)*0.5;
    newkappa(v) = ss*(ss-a)*(ss-b)*(ss-c)/(a*b*c)^2;

    a = norm([bestx(v+1)-bestx(v+2),besty(v+1)-besty(v+2)]);
    b = norm([newx-bestx(v+1),newy-besty(v+1)]);
    c = norm([newx-bestx(v+2),newy-besty(v+2)]);
    ss = (a+b+c)*0.5;
    newkappa(v+1) = ss*(ss-a)*(ss-b)*(ss-c)/(a*b*c)^2;

    score = sum(newkappa);
    if score < bestscore
        %disp([v,offset,score]);
        bestline(v)=offset;
        bestx(v)=newx;
        besty(v)=newy;
        kappa=newkappa;
        bestscore = score;
    end
end
disp(bestscore)
newx=x+deltax.*bestline;
newy=y+deltay.*bestline;
news=zeros(length,1);
for i=2:length
    news(i)=news(i-1)+norm([newx(i)-newx(i-1),newy(i)-newy(i-1)]);
end
%disp(bestline);
plot(x,y,"-",newx,newy,"--");
axis equal;
kappa=sqrt(16*kappa);
end