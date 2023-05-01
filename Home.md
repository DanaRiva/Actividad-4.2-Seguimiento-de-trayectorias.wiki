# Actividad 4.2 Seguimiento de trayectorias
Dana Marian Rivera Oropeza - A00830027 \
Daniela Berenice Hernández de Vicente - A01735346 \
Alejandro Armenta Arellano - A01734879

Limpiamos la pantalla y los valores anteriores de las variables, generamos el vector de posiciones y asignamos los valores del tiempo y la frecuencia de muestreo de la simulación
``` matlab
clear all
close all
clc

tf=40;             
ts=0.09;           
t=0:ts:tf;         
N= length(t); 
```

Asignamos los valores iniciales de posición y de control en cada uno de los ejes correspondientes
``` matlab
x1(1)=0;  
y1(1)=0;  
phi(1)=0; 

hx(1)= x1(1);     
hy(1)= y1(1); 
```

Asignamos las ecuaciones que describen la trayectoria ideal que debería trazar el robot y a partir de esta trayectoria deseada le damos valores a la velocidad en X y en Y que serían las primeras derivadas de los parámetros de la trayectoria
``` matlab
hxd=2*cos(0.2*t);
hyd=2*sin(0.4*t);

hxdp=-2*0.2*sin(0.2*t);
hydp=2*0.4*cos(0.4*t);
```

Iniciamos el ciclo de la simulación en el que definimos el error y la ganancia, de igual manera creamos las matrices de movimiento en 2D y finalmente aplicamos el control al robot
``` matlab
for k=1:N 

    hxe(k)=hxd(k)-hx(k);
    hye(k)=hyd(k)-hy(k);
    
    he= [hxe(k);hye(k)];

    Error(k)= sqrt(hxe(k)^2 +hye(k)^2);

    J=[cos(phi(k)) -sin(phi(k));... 
       sin(phi(k)) cos(phi(k))];

    K=[.85 0;...
       0 .85];

    hdp=[hxdp(k);hydp(k)];

    qpRef= pinv(J)*(hdp + K*he);

    v(k)= qpRef(1);   
    w(k)= qpRef(2);   

    phi(k+1)=phi(k)+w(k)*ts; 
    
    xp1=v(k)*cos(phi(k)); 
    yp1=v(k)*sin(phi(k));
 
    x1(k+1)=x1(k)+ ts*xp1; 
    y1(k+1)=y1(k)+ ts*yp1; 

    hx(k+1)=x1(k+1); 
    hy(k+1)=y1(k+1);
     

end
```

Configuramos la gráfica de fondo usada para la simulación que sirve como referencia para dimensionar el movimiento descrito por el carrito
``` matlab
scene=figure;  
set(scene,'Color','white'); 
set(gca,'FontWeight','bold') ;
sizeScreen=get(0,'ScreenSize'); 
set(scene,'position',sizeScreen); 
camlight('headlight'); 
axis equal; 
grid on; 
box on; 
xlabel('x(m)'); ylabel('y(m)'); zlabel('z(m)');

view([-0.1 45]); 
axis([-8 8 -8 8 0 1]);

scale = 4;
MobileRobot;
H1=MobilePlot(x1(1),y1(1),phi(1),scale);hold on;

H2=plot3(hx(1),hy(1),0,'r','lineWidth',2);
H3=plot3(hxd,hyd,zeros(1,N),'g','lineWidth',2);  
```

Iniciamos la simulación del movimiento del carrito reasignando variables según el movimiento que se genera, recorre todo el vector N para pasar por cada una de las muestras dentro del tiempo establecido
``` matlab
step=1; 

for k=1:step:N

    delete(H1);    
    delete(H2);
    
    H1=MobilePlot(x1(k),y1(k),phi(k),scale);
    H2=plot3(hx(1:k),hy(1:k),zeros(1,k),'r','lineWidth',2);
    
    pause(ts);

end
```

Finalmente se generan las gráficas que nos muestran los cambios en la velocidad lineal, angular y el error, dejándonos ver la variación a lo largo del recorrido que se genera
``` matlab
graph=figure;  
set(graph,'position',sizeScreen); 
subplot(311)
plot(t,v,'b','LineWidth',2),grid('on'),xlabel('Tiempo
[s]'),ylabel('m/s'),legend('Velocidad Lineal (v)');
subplot(312)
plot(t,w,'g','LineWidth',2),grid('on'),xlabel('Tiempo [s]'),ylabel('[rad/s]'),legend('Velocidad Angular (w)');
subplot(313)
plot(t,Error,'r','LineWidth',2),grid('on'),xlabel('Tiempo [s]'),ylabel('[metros]'),legend('Error de posición (m)');
```

## Resultados

### a) x =2cos(0.2*t), y = 2sen(0.4*t)
![a_trayectoria](https://user-images.githubusercontent.com/100874942/235329640-f1fcb281-ae86-436e-bfc5-3b049bdda65e.jpg)

![a_grafica](https://user-images.githubusercontent.com/100874942/235329641-bc4fe74c-2b3f-47c5-9dc8-76deeecd6710.jpg)

### b) x =t−3sen(t), y = 4−3cos(t)
![b_trayectoria](https://user-images.githubusercontent.com/100874942/235330451-86422bd6-0832-4226-b375-7b172ee85857.jpg)

![b_graficas](https://user-images.githubusercontent.com/100874942/235330454-063cf51a-5a82-479c-bb04-0050f93ebb15.jpg)

### c) x =3cos(t)−cos(3t), y = 4sin(3t)
![c_trayectoria](https://user-images.githubusercontent.com/100874942/235331054-bfe5771a-3bca-4457-b532-fd14b0d5e3a3.jpg)
![c_graficas](https://user-images.githubusercontent.com/100874942/235331057-9c7b62e4-da11-42a1-b8eb-73fee4839849.jpg)

### d) x = cos(t) + 1/2cos(7t) + 1/3sen(17t), y = sen(t) + 1/2sen(7t) + 1/3cos(17t)
![d_trayectoria](https://user-images.githubusercontent.com/100874942/235331869-140e53e4-41aa-4cc6-a5e1-02c9fda90a68.jpg)
![d_graficas](https://user-images.githubusercontent.com/100874942/235331870-ae5f982e-ad3e-4350-a254-51f3e1a8dcb3.jpg)

### e) x =17cos(t)+7cos(17+7t), y = 17sen(t) −7sen(17+7t), t ∈ [0,2π]
![e_trayectoria](https://user-images.githubusercontent.com/100874942/235332696-3f0851f6-caa2-4231-950d-7de0d67845f0.jpg)
![e_graficas](https://user-images.githubusercontent.com/100874942/235332694-54a9973e-3f7f-4b80-b063-589eee9a8f8d.jpg)

### f) x =2cos(t), y = 2sen(t)
![f_trayectoria](https://user-images.githubusercontent.com/100874942/235332875-1c716e24-016a-4424-aadf-c6ec70275c1e.jpg)
![f_graficas](https://user-images.githubusercontent.com/100874942/235332882-1f500acd-996b-481f-8903-2e26174c68df.jpg)

### g) x =5t−4sen(t), y = 5t−4cos(t)
![g_trayectoria](https://user-images.githubusercontent.com/100874942/235386643-3c13f5b0-46fc-4567-9425-fb320ae3c77c.jpg)

![g_graficas](https://user-images.githubusercontent.com/100874942/235386637-aa08a6b2-0d6c-48a8-89a7-01fdab56bcbc.jpg)

### h) x =4cos(t)+cos(4t), y = 4sen(t) −sen(4t)
![h_trayectoria](https://user-images.githubusercontent.com/100874942/235387468-a4737272-4329-478d-93cf-62a18d8fde90.jpg)
![h_graficas](https://user-images.githubusercontent.com/100874942/235387480-6ad2c2e6-8d63-4373-b5e7-8687228991a2.jpg)


