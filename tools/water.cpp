#include "../horizon/render.h"
// Host test: fly low over every map, freeplay and long haul, and check no building stands in water.
//   clang++ -std=c++17 -O2 -o /tmp/water tools/water.cpp && /tmp/water
static Sim s; static View v;
int main(){ int fails=0;
 for(int loc=0;loc<LOC_COUNT;loc++) for(int mode=0;mode<2;mode++){ memset(&s,0,sizeof s); s.mode=mode?ROUTE:FREEPLAY; s.longHaul=mode; s.location=(Location)loc; s.rng=99+loc; s.wxChoice=1; simReset(s);
  if(mode){ s.homeLand=(Location)loc; }
  hostWetBuildings=hostBuildings=0;
  // fly a grid of low passes over the whole map, including the coasts, bay and river
  float y0 = mode ? -6000 : -9000, y1 = mode ? s.airports[1].y + 6000 : 12000;
  for(float y=y0;y<y1;y+=1500) for(float x=-9000;x<9000;x+=1500) for(float yaw: {0.f,1.6f,3.1f,4.7f}){
    if(mode){ int side = y > s.airports[1].y/2; if(s.landSide!=side) haulWorld(s,side); }
    placeAir(s,x,y,250,yaw,100); s.cam=CAM_CHASE; simView(s,v); }
  printf("%-8s %-9s buildings %6d in water %d\n", LOCATIONS[loc].name, mode?"long haul":"freeplay", hostBuildings, hostWetBuildings); fails += hostWetBuildings>0; }
 printf("%d failures\n",fails); }
