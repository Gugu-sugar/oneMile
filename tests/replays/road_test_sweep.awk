# T012：把 road_test_sweep 的 CSV 按「车速段 × 路面事件」汇总成一张表。
# 用法：awk -f tests/replays/road_test_sweep.awk out/sweep.csv
# 列：drop 掉出几根薯条，top 最高的薯条离盒底 mm，soup0/soup1 窗口前后的汤，ay 箱子竖直加速度 m/s²，
#     geffmax 等效重力竖直分量的最大值（> 0 表示箱底往下拉得比自由落体还快），comp 悬挂最大压缩 cm，jerk 相邻两步 ay 的最大变化，air 轮子离地的步数
BEGIN{FS=","; L=155}
NR==1{for(i=1;i<=NF;i++)c[$i]=i; next}
{
  z=$c["ride.z"]; d=-z; k=int(d/L); if(k>3) next; x=d-k*L;
  if(x<40) w=""; else if(x<65) w="bump"; else if(x<90) w="manhole"; else if(x<115) w="pothole"; else if(x<127) w="curb_up"; else if(x<150) w="curb_down"; else w="";
  ay=$c["box.ay"]; gy=$c["box.geff_y"];
  if(w!=""){ key=k SUBSEP w;
    if(!(key in n)){n[key]=0; in0[key]=$c["fries.in_count"]; s0[key]=$c["soup.fraction"]; aymin[key]=1e9; aymax[key]=-1e9; gmax[key]=-1e9; top[key]=0; comp[key]=-1e9; jerk[key]=0; kmh[key]=$c["ride.kmh"]; air[key]=0}
    n[key]++; inN[key]=$c["fries.in_count"]; s1[key]=$c["soup.fraction"];
    if(ay<aymin[key])aymin[key]=ay; if(ay>aymax[key])aymax[key]=ay; if(gy>gmax[key])gmax[key]=gy;
    if($c["fries.top_mm"]>top[key])top[key]=$c["fries.top_mm"];
    cf=$c["ride.susp_f_cm"]; cr=$c["ride.susp_r_cm"]; if(cf>comp[key])comp[key]=cf; if(cr>comp[key])comp[key]=cr;
    if(prevw==w && prevk==k){dj=ay-prevay; if(dj<0)dj=-dj; if(dj>jerk[key])jerk[key]=dj}
    if($c["ride.air_f"]>0||$c["ride.air_r"]>0) air[key]++;
  }
  prevay=ay; prevw=w; prevk=k;
}
END{
  printf "%-4s %-10s %5s %6s %7s %7s %8s %8s %8s %7s %7s %5s\n","kmh","event","drop","top","soup0","soup1","ay_min","ay_max","geffmax","comp","jerk","air";
  split("bump manhole pothole curb_up curb_down",E," ");
  for(k=0;k<4;k++) for(e=1;e<=5;e++){key=k SUBSEP E[e]; if(!(key in n))continue;
    printf "%-4.0f %-10s %5d %6.1f %7.3f %7.3f %8.1f %8.1f %8.1f %7.2f %7.1f %5d\n",kmh[key],E[e],in0[key]-inN[key],top[key],s0[key],s1[key],aymin[key],aymax[key],gmax[key],comp[key],jerk[key],air[key]}
}
