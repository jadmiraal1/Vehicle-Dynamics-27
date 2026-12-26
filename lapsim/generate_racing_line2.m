function [s, kappa, x, y, prov] = generate_racing_line2(track_name,width)
[s,kappa,x,y,prov] = load_track(track_name);

[v,t,E] = lap_sim(vehicle_params, s, kappa, 0, 0);
%disp(t);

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

for generation = 1:10000
    nudge = 0.0001;
    if mod(generation,2) == 0
        nudge = -nudge;
    end

    if mod(generation,5000) == 0
       %toc
        %disp(bestscore);
        %disp(nudge);
       %tic
    end

    for v = 3:length-3
        offset = min(max(bestline(v) + nudge, -width), width);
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
end

%disp(bestscore)
newx=x+deltax.*bestline;
newy=y+deltay.*bestline;
news=zeros(length,1);

for i=2:length
    news(i)=news(i-1)+norm([newx(i)-newx(i-1),newy(i)-newy(i-1)]);
end

%disp(bestline);
%plot(x,y,"-",newx,newy,"--");
%axis equal;
kappa=sqrt(16*kappa);
s=news;
x=newx;
y=newy;

[v,t,E] = lap_sim(vehicle_params, s, kappa, 0, 0);
%disp(t);

end