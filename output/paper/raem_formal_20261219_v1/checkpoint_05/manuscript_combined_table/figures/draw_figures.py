#!/usr/bin/env python3
"""Editable scientific figure sources for the Chinese manuscript.
Regenerate PNG, SVG and vector PDF assets beside this script.
These are method schematics, not measurements or experimental results.
"""
from pathlib import Path
import argparse
import os
import tempfile
os.environ.setdefault("MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / "paper_mpl_cache"))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle
from matplotlib.font_manager import FontProperties

parser=argparse.ArgumentParser()
parser.add_argument('--out',type=Path,default=Path(__file__).resolve().parent)
parser.add_argument('--font',type=Path,default=Path(__file__).resolve().parent.parent / 'fonts' / 'FandolHei-Regular.otf')
args=parser.parse_args(); args.out.mkdir(parents=True,exist_ok=True)
fp=FontProperties(fname=str(args.font))
matplotlib.rcParams.update({'pdf.fonttype':3,'svg.fonttype':'none','axes.unicode_minus':False,'mathtext.fontset':'dejavuserif'})
C={'ink':'#203247','muted':'#5E6D7E','blue':'#2774AD','teal':'#13857D','orange':'#B77527','violet':'#7162A7','line':'#9AA9B8','pale':'#F6F8FB'}

def canvas(w,h):
 fig,ax=plt.subplots(figsize=(w/100,h/100));fig.patch.set_facecolor('white')
 fig.subplots_adjust(left=0,right=1,bottom=0,top=1)
 ax.set_xlim(0,w);ax.set_ylim(0,h);ax.axis('off');return fig,ax

def text(ax,x,y,s,size=14,color=None,ha='center',va='center',weight='normal',**kw):
 return ax.text(x,y,s,fontproperties=fp,fontsize=size,color=color or C['ink'],ha=ha,va=va,fontweight=weight,linespacing=1.45,**kw)

def box(ax,x,y,w,h,fc='white',ec=None,r=9,lw=1.3,**kw):
 patch=FancyBboxPatch((x,y),w,h,boxstyle=f'round,pad=0,rounding_size={r}',facecolor=fc,edgecolor=ec or C['line'],linewidth=lw,**kw)
 ax.add_patch(patch);return patch

def arrow(ax,points,color=None,dashed=False,dotted=False,lw=1.7):
 color=color or C['ink']
 for a,b in zip(points[:-2],points[1:-1]):
  ax.plot([a[0],b[0]],[a[1],b[1]],color=color,lw=lw,ls='--' if dashed else ':' if dotted else '-',solid_capstyle='round',zorder=2)
 a,b=points[-2:]
 patch=FancyArrowPatch(a,b,arrowstyle='-|>',mutation_scale=14,linewidth=lw,color=color,linestyle='--' if dashed else ':' if dotted else '-',shrinkA=0,shrinkB=1,zorder=3)
 ax.add_patch(patch)

def save(fig,stem):
 for ext in ('pdf','svg','png'):
  fig.savefig(args.out/f'{stem}.{ext}',dpi=400,facecolor='white',metadata={'Creator':'Matplotlib; editable source draw_figures.py'} if ext=='pdf' else None)
 plt.close(fig)

fig,ax=canvas(1440,700)
box(ax,45,615,660,51,fc='#EDF4FB',ec='#ADC4DA')
text(ax,375,640,'感知：配准回波 / 实际射线 / 位姿 / 雷达高度',15)
box(ax,735,615,660,51,fc='#F5F1E9',ec='#CDBB9B')
text(ax,1065,640,'任务：平层探索 / 跨层通行 / 返航',15)
for x in (202.5,547.5):arrow(ax,[(x,615),(x,556)],color=C['blue'])
arrow(ax,[(892.5,615),(892.5,556)],color=C['orange'])
mods=[
 ('A','增量层析建图',45,C['blue'],'#EFF5FB',['逐列融合回波与净空证据','区间有序 · 支撑状态确认','已确认区间建立物理节点','变化区间及依赖邻域更新'],'物理节点 · 支撑/净空证据'),
 ('B','一致查询与前沿维护',390,C['teal'],'#EFF8F6',['当前主雷达高度查询','已知 / 障碍 / 未知','前沿资格检查与聚类','物理节点及查询引用复用'],'前沿格 · 探索簇'),
 ('C','观测决策与统一导航',735,C['orange'],'#FBF6EE',['停车 · 视野 · 遮挡检查','观测收益与实际路径代价','完整安全路径优先','失败后最大安全推进'],'完整 / 分段 / 恢复 / 暂缓'),
 ('D','局部轨迹执行',1080,C['violet'],'#F5F2FA',['整条参考路径作为约束','连续轨迹与平滑速度','局部运动安全检查','最终到达与零速停车'],'执行状态 · 实际停车反馈'),
]
for key,title,x,col,bg,lines,output in mods:
 box(ax,x,250,315,305,fc=bg,ec=col,lw=1.7)
 ax.plot([x+13,x+302],[504,504],color=col,lw=1.0,alpha=.6)
 text(ax,x+26,531,key,13,color=col,weight='bold')
 text(ax,x+177,531,title,16,color=col)
 for y,line in zip((467,425,383,341),lines):text(ax,x+157.5,y,line,14)
 box(ax,x+11,262,293,40,fc='white',ec='none',r=6)
 text(ax,x+157.5,282,output,12,color=col)
for left in (360,705,1050):arrow(ax,[(left+1,402),(left+29,402)],lw=1.8)
arrow(ax,[(250,250),(250,200),(800,200),(800,249)],color=C['muted'],dotted=True,lw=1.6)
text(ax,523,177,'通行、停车与遮挡验证所需的地图证据',13,color=C['muted'])
arrow(ax,[(1225,250),(1225,133),(978,133),(978,249)],color=C['violet'],dashed=True,lw=1.6)
text(ax,1102,109,'到达 / 失败 / 停车回执',12,color=C['violet'])
arrow(ax,[(1332,250),(1332,65),(102,65),(102,249)],color=C['orange'],dashed=True,lw=1.7)
text(ax,704,42,'运动与定向补扫带来新观测；任务状态与相关证据共同决定下一次调度',13,color=C['orange'])
text(ax,720,13,'实线：主数据流     点线：地图依据     虚线：执行与感知反馈',10.5,color=C['muted'])
save(fig,'system_architecture')

fig,ax=canvas(1440,630)
for idx,(x,title,note) in enumerate([
 (25,'（a）支撑已知，净空待确认','保留实测支撑与待确认记录'),
 (505,'（b）有限通行区间已确认','实测相邻边界给出几何净空估计'),
 (985,'（c）无顶面回波的例外','实测顶面仍未知，连续净空已确认'),
]):
 box(ax,x,67,430,528,fc='white',ec='#CED8E1',r=9,lw=1.1)
 text(ax,x+215,565,title,16)
 text(ax,x+215,531,note,12,color=C['muted'])
 x0=x+112;x1=x+262;g=161;u=442;q=358;mid=(g+u)/2
 arrow(ax,[(x+55,137),(x+55,495)],color=C['line'],lw=1.0)
 text(ax,x+55,510,'$z$',14,color=C['muted'])
 if idx==0:
  ax.add_patch(Rectangle((x0,g),x1-x0,u-g,facecolor='#FCF2DF',edgecolor='#D5B988',hatch='..',linewidth=.6))
  text(ax,(x0+x1)/2,280,'未知',15,color=C['orange'])
 else:
  ax.add_patch(Rectangle((x0,g),x1-x0,u-g,facecolor='#E1F2EA',edgecolor='#B5DACA',hatch='///' if idx==2 else None,linewidth=.7))
  text(ax,(x0+x1)/2,210,'几何净空估计' if idx==1 else '射线连续净空',12,color=C['teal'])
 ax.add_patch(Rectangle((x0-13,g-12),x1-x0+26,12,facecolor=C['ink'],edgecolor='none'))
 text(ax,x+302,g-3,'$G$',16)
 ax.plot([x+75,x1+10],[q,q],color=C['blue'],ls=(0,(4,3)),lw=1.4)
 text(ax,x+76,q+19,'$z_q$',14,color=C['blue'],ha='left')
 if idx==1:
  ax.add_patch(Rectangle((x0-13,u),x1-x0+26,12,facecolor=C['ink'],edgecolor='none'))
  text(ax,x+314,u+4,'$U=C$',15)
 elif idx==2:
  ax.plot([x0-13,x1+13],[u,u],color=C['teal'],ls=(0,(5,3)),lw=1.8)
  text(ax,x+336,u+3,r'$U=C_{\mathrm{clear}}$',14)
  text(ax,(x0+x1)/2,479,'实测 $C$ 未知',13,color=C['muted'])
 else:
  text(ax,(x0+x1)/2,476,'上方证据不足',13,color=C['orange'])
 if idx>0:
  ax.plot([(x0+x1)/2,x1+19],[mid,mid],color=C['blue'],lw=1.1)
  ax.scatter([(x0+x1)/2],[mid],s=90,color=C['blue'],edgecolor='white',linewidth=1,zorder=5)
  text(ax,x+316,mid,'节点 $z$',14,color=C['blue'])
 outputs=['不建立节点，不计算中点','确认后建立单一物理节点','净空上界不记作实测顶面']
 text(ax,x+215,105,outputs[idx],14,color=C['orange'] if idx==0 else C['teal'])
text(ax,720,39,'黑色实线：实测表面     实色：有限几何间隙     斜线：射线净空证据     蓝色虚线：查询高度',12,color=C['muted'])
text(ax,720,14,'示意图：节点高度为已确认区间中点；查询仅引用既有节点，不增加实测证据',11.5,color=C['muted'])
save(fig,'evidence_and_nodes')



# One column: insertion splits one admitted passage while another node survives.
# Both child passages in this schematic are assumed to pass their own admission.
fig,ax=canvas(1440,900)
for x,title,note in [
 (25,'（a）新增表面前','同列中的两个已确认通行区间'),
 (505,'（b）插入新占据记录后','原节点撤销，子区间分别验收'),
]:
 box(ax,x,91,430,761,fc='white',ec='#CED8E1',r=9,lw=1.2)
 text(ax,x+215,821,title,17)
 text(ax,x+215,783,note,12,color=C['muted'])
 x0=x+116;x1=x+250;g1=188;a2=340;b2=390;a3=710
 arrow(ax,[(x+62,147),(x+62,750)],color=C['line'],lw=1.0)
 text(ax,x+62,764,'$z$',14,color=C['muted'])
 ax.add_patch(Rectangle((x0,g1),x1-x0,a2-g1,facecolor='#EAF2FC',edgecolor='#B8CDE5',linewidth=.7))
 if x==25:
  ax.add_patch(Rectangle((x0,b2),x1-x0,a3-b2,facecolor='#E3F1EC',edgecolor='#BCD8CC',linewidth=.7))
 else:
  for lo,hi,col in ((b2,535,'#F0EBF8'),(555,a3,'#E3F1EC')):
   ax.add_patch(Rectangle((x0,lo),x1-x0,hi-lo,facecolor=col,edgecolor='#C9D1DA',linewidth=.7))
 for lo,hi in ((166,g1),(a2,b2),(a3,731)):
  ax.add_patch(Rectangle((x0-13,lo),x1-x0+26,hi-lo,facecolor=C['ink'],edgecolor='none'))
 for y,label in ((g1,'$b_1$'),(a2,'$a_2$'),(b2,'$b_2$'),(a3,'$a_3$')):
  text(ax,x+303,y,label,15)
 middle=(g1+a2)/2
 ax.plot([(x0+x1)/2,x1+18],[middle,middle],color=C['blue'],lw=1.0)
 ax.scatter([(x0+x1)/2],[middle],s=85,color=C['blue'],edgecolor='white',linewidth=.8,zorder=5)
 text(ax,x+310,middle,'$n_1$',16,color=C['blue'])
 text(ax,(x0+x1)/2,222,'$I_1$',15,color=C['blue'])
 if x==25:
  mid=(b2+a3)/2
  ax.plot([(x0+x1)/2,x1+18],[mid,mid],color=C['orange'],lw=1.0)
  ax.scatter([(x0+x1)/2],[mid],s=85,color=C['orange'],edgecolor='white',linewidth=.8,zorder=5)
  text(ax,x+310,mid,'$n_2$',16,color=C['orange'])
  text(ax,(x0+x1)/2,654,'$I_2$',17,color=C['teal'])
  text(ax,x+215,120,'保留区间来源、边界与节点记录',13,color=C['muted'])
 else:
  ax.add_patch(Rectangle((x0-13,535),x1-x0+26,20,facecolor=C['orange'],edgecolor='#805522',linewidth=1.0))
  ax.scatter([x0+9,x0+35,x0+61,x0+87,x0+113],[545]*5,s=13,color='#F9D28D',zorder=5)
  text(ax,x+329,546,r'$[a_*,b_*]$',15,color=C['orange'])
  for lo,hi,name,col in ((b2,535,r'$n_{2a}$',C['violet']),(555,a3,r'$n_{2b}$',C['teal'])):
   mid=(lo+hi)/2
   ax.plot([(x0+x1)/2,x1+18],[mid,mid],color=col,lw=1.0)
   ax.scatter([(x0+x1)/2],[mid],s=85,color=col,edgecolor='white',linewidth=.8,zorder=5)
   text(ax,x+312,mid,name,16,color=col)
  text(ax,(x0+x1)/2,424,r'$I_{2a}$',14,color=C['violet'])
  text(ax,(x0+x1)/2,672,r'$I_{2b}$',14,color=C['teal'])
  text(ax,x+215,120,'$n_1$ 原样复用；$n_2$ 不再引用',13,color=C['blue'])
arrow(ax,[(459,545),(496,545)],color=C['orange'],lw=2)
text(ax,478,581,'新回波',11.5,color=C['orange'])
box(ax,985,91,430,761,fc='#F8FAFC',ec='#CED8E1',r=9,lw=1.2)
text(ax,1200,821,'（c）按依赖传播变化',17)
text(ax,1200,783,'节点复用与邻域安全更新分开处理',12,color=C['muted'])
steps=[
 (650,'列内有序融合','新增回波与历史占据记录归并',C['blue']),
 (490,'区间与节点比较','新增 / 变化 / 删除 / 未变化',C['orange']),
 (330,'必要邻域安全代价','坡度 / 起伏 / 足迹 / 膨胀',C['teal']),
 (170,'相关查询与任务依赖','前沿 / 缓存 / 显示片段',C['violet']),
]
for idx,(y,title,line,col) in enumerate(steps):
 box(ax,1018,y,364,95,fc='white',ec=col,r=7,lw=1.3)
 text(ax,1200,y+62,title,15,color=col)
 text(ax,1200,y+29,line,12.5,color=C['ink'])
 if idx<len(steps)-1:arrow(ax,[(1200,y-3),(1200,y-63)],color=C['line'],lw=1.2)
text(ax,1200,123,'不重建无关区间，不补齐未知邻格',12.5,color=C['muted'])
text(ax,720,57,'示例中两个子区间均满足各自的支撑与净空准入；不满足者只保留候选证据，不建立节点',12.5,color=C['muted'])
text(ax,720,28,'占据条带与通行间隙沿高度有序；示意图不表示具体尺寸或实验数据',12,color=C['muted'])
save(fig,'interval_update_and_reuse')

# Separate raw wall continuity from the navigation exclusion of small gaps.
fig,ax=canvas(1440,690)
for idx,(x,title,note) in enumerate([
 (25,'（a）回波连续性合并',r'$d<\tau_z$：更新原始几何跨度'),
 (505,'（b）净空不足，排除通行',r'$\tau_z\leq d<h_{\min}$：保留原始边界'),
 (985,'（c）候选高通区间',r'$d\geq h_{\min}$：继续检查支撑来源'),
]):
 box(ax,x,90,430,560,fc='white',ec='#CED8E1',r=9,lw=1.2)
 text(ax,x+215,618,title,17)
 text(ax,x+215,578,note,14,color=C['muted'])
 low=205;bottom=165;top=515
 gap=(23,93,224)[idx];upper=low+gap
 if idx<2:
  for cx in (x+99,x+295):
   ax.add_patch(Rectangle((cx-36,bottom),72,low-bottom,facecolor=C['ink'],edgecolor='none'))
   ax.add_patch(Rectangle((cx-36,upper),72,top-upper,facecolor=C['ink'],edgecolor='none'))
  # left: the untouched raw spans; right: the merged product
  ax.plot([x+138,x+157],[low,low],color=C['muted'],lw=.9)
  ax.plot([x+138,x+157],[upper,upper],color=C['muted'],lw=.9)
  ax.annotate('',xy=(x+151,upper),xytext=(x+151,low),arrowprops=dict(arrowstyle='<->',color=C['muted'],lw=1))
  text(ax,x+170,(low+upper)/2,'$d$',14,color=C['muted'])
  arrow(ax,[(x+180,367),(x+233,367)],color=C['line'])
  ax.add_patch(Rectangle((x+259,low),72,gap,
   facecolor='#DCE5EF' if idx==0 else '#FBE7CB',edgecolor=C['blue'] if idx==0 else C['orange'],
   hatch='...' if idx==0 else '///',linewidth=1))
  text(ax,x+99,135,'原始跨度',12)
  text(ax,x+295,135,'几何归并' if idx==0 else '导航排除层',12,color=C['blue'] if idx==0 else C['orange'])
  text(ax,x+215,552,'上方跨度',11.5,color=C['muted'])
 else:
  cx=x+178
  for lo,hi in ((bottom,low),(upper,top)):
   ax.add_patch(Rectangle((cx-56,lo),112,hi-lo,facecolor=C['ink'],edgecolor='none'))
  ax.add_patch(Rectangle((cx-56,low),112,gap,facecolor='#E2F2EA',edgecolor='#B2D6C3',lw=1))
  ax.plot([cx+57,x+323],[low,low],lw=.9,color=C['muted'])
  ax.plot([cx+57,x+323],[upper,upper],lw=.9,color=C['muted'])
  ax.annotate('',xy=(x+305,upper),xytext=(x+305,low),arrowprops=dict(arrowstyle='<->',color=C['teal'],lw=1.2))
  text(ax,x+340,(low+upper)/2,'$d$',15,color=C['teal'])
  text(ax,cx,upper+14,'$C$',14,color='white')
  text(ax,cx,low-17,'$G$',14,color='white')
  text(ax,cx,(low+upper)/2,'候选间隙',14,color=C['teal'])
  text(ax,x+215,135,'支撑确认后才建立节点',13,color=C['teal'])
text(ax,720,57,'深色：原始墙柱 / 表面跨度    点纹：连续性归并    橙色斜纹：低净空排除    绿色：候选高通间隙',12.5,color=C['muted'])
text(ax,720,27,'导航排除不改写原始实测边界；满足净空只是节点准入的一部分。示意图不表示具体尺寸。',12,color=C['muted'])
save(fig,'wall_gap_classification')

# Cost composition, footprint hard constraints, and typed planning state.
from matplotlib.patches import Circle
fig,ax=canvas(1440,720)
for x,title,note in [
 (25,'（a）节点地形代价','实测支撑参与地形计算'),
 (505,'（b）足迹与安全余量','中心已知不等于足迹安全'),
 (985,'（c）代价与原因共同返回','拒绝原因决定后续处理'),
]:
 box(ax,x,107,430,575,fc='white',ec='#CED8E1',r=9,lw=1.2)
 text(ax,x+215,648,title,17)
 text(ax,x+215,612,note,12.5,color=C['muted'])
for x,title,formula,col in [
 (51,'有效净空',r'$h=U-G$',C['blue']),
 (246,'邻域支撑高差',r'$\delta_x,\ \delta_y$',C['teal']),
]:
 box(ax,x,501,182,76,fc='#F4F8FC',ec=col,r=7)
 text(ax,x+91,551,title,13,color=col)
 text(ax,x+91,521,formula,15,color=col)
for x,title,formula,col in [
 (51,'净空代价',r'$c_{\mathrm{clr}}$',C['blue']),
 (246,'地形起伏代价',r'$c_{\mathrm{rel}}$',C['teal']),
]:
 arrow(ax,[(x+91,498),(x+91,468)],color=col,lw=1.2)
 box(ax,x,391,182,76,fc='white',ec=col,r=7)
 text(ax,x+91,441,title,13,color=col)
 text(ax,x+91,411,formula,15,color=col)
arrow(ax,[(142,387),(142,361),(240,361),(240,332)],color=C['muted'],lw=1.1)
arrow(ax,[(337,387),(337,361),(240,361)],color=C['muted'],lw=1.1)
box(ax,78,257,324,75,fc='#FBF5EA',ec=C['orange'],r=7)
text(ax,240,307,'基础地形代价',14,color=C['orange'])
text(ax,240,276,r'$T=c_{\mathrm{clr}}+c_{\mathrm{rel}}$',16,color=C['orange'])
arrow(ax,[(240,254),(240,225)],color=C['muted'],lw=1.2)
box(ax,78,149,324,75,fc='#F4F1FA',ec=C['violet'],r=7)
text(ax,240,198,'邻域加权最大值膨胀',14,color=C['violet'])
text(ax,240,166,r'$\widetilde T(n)=\max_u\ w(d_{nu})T(u)$',14,color=C['violet'])
# This is an explanatory planar footprint, not a measured grid.
gridx=555;gridy=276;cell=36
for i in range(9):
 for j in range(8):
  unknown=i>=7
  hard=(i==2 and j in (3,4))
  color='#E1E5EA' if unknown else '#F4D8B5' if hard else '#E9F3EE'
  ax.add_patch(Rectangle((gridx+i*cell,gridy+j*cell),cell,cell,
   facecolor=color,edgecolor='white',lw=1))
cx=gridx+4.5*cell;cy=gridy+4*cell
ax.add_patch(Circle((cx,cy),80,fill=False,ec=C['blue'],lw=1.8,zorder=4))
ax.add_patch(Circle((cx,cy),108,fill=False,ec=C['blue'],lw=1.6,ls='--',zorder=4))
ax.scatter([cx],[cy],s=80,color=C['blue'],edgecolor='white',lw=1,zorder=5)
text(ax,cx+18,cy-20,'$n$',15,color=C['blue'])
arrow(ax,[(cx,cy),(cx,cy+80)],color=C['blue'],lw=1.1)
text(ax,cx+19,cy+47,'$R$',14,color=C['blue'])
text(ax,720,247,r'虚线范围：$R+\epsilon_s$',14,color=C['blue'])
for x,y,s,col in [
 (558,205,'已确认支撑','#78AE97'),
 (735,205,'证据不足','#B8C1CD'),
 (558,165,'已知不安全','#D9A464'),
]:
 ax.add_patch(Rectangle((x,y-8),18,18,facecolor=col,edgecolor='none'))
 text(ax,x+26,y+1,s,12,ha='left')
text(ax,720,124,'立面与踏面按真实支撑关系复核',12,color=C['muted'])
states=[
 (505,'可准入','代价合格 + 硬约束通过',C['teal'],'#EFF8F3'),
 (391,'代价超限','不作为当前可行节点',C['orange'],'#FCF5E9'),
 (277,'证据不足','缺支撑 / 缺测 / 尚未评估',C['muted'],'#F1F4F7'),
 (163,'已知不安全','实体冲突 / 净空或地形超限','#A2534B','#FBF0ED'),
]
for y,title,note,col,bg in states:
 box(ax,1012,y,376,78,fc=bg,ec=col,r=7,lw=1.1)
 text(ax,1200,y+53,title,14.5,color=col)
 text(ax,1200,y+22,note,12)
arrow(ax,[(458,358),(496,358)],color=C['line'],lw=1.6)
arrow(ax,[(938,358),(976,358)],color=C['line'],lw=1.6)
text(ax,720,73,'缓存：基础代价 / 膨胀结果 / 导航状态；变化节点及必要依赖更新，无关节点继续复用',13,color=C['muted'])
text(ax,720,39,'通行准入不替代终点停车验收；足迹内的未知与实体冲突分别记录，不以同一阻断数值代替原因',12,color=C['muted'])
text(ax,720,14,'概念示意：无实验数值；此处为节点代价，累计路径代价与实际路线长度另行定义',11.5,color=C['muted'])
save(fig,'traversability_cost')

# Bounded streaming surface statistics; do not imply a variance accumulator.
fig,ax=canvas(1440,610)
for x,title,note in [
 (25,'（a）高度组内累计','仅匹配同一完整噪声高度带'),
 (505,'（b）成熟前后分开处理','冻结统计均值，不冻结观测证据'),
 (985,'（c）统计与几何各司其职','新增证据仍可改变区间及节点'),
]:
 box(ax,x,83,430,492,fc='white',ec='#CED8E1',r=9,lw=1.2)
 text(ax,x+215,543,title,17)
 text(ax,x+215,508,note,12.5,color=C['muted'])
box(ax,65,398,350,74,fc='#F0F5FB',ec=C['blue'],r=7)
text(ax,240,447,r'新回波 $z$ 与历史范围 $[\ell,u]$',14,color=C['blue'])
text(ax,240,416,r'$\max(u,z)-\min(\ell,z)\leq\varepsilon_G$',15,color=C['blue'])
arrow(ax,[(240,395),(240,366)],color=C['teal'])
text(ax,273,381,'匹配',11,color=C['teal'],ha='left')
box(ax,65,253,350,111,fc='#EFF8F3',ec=C['teal'],r=7)
text(ax,240,338,'递推均值与数量',14,color=C['teal'])
text(ax,240,304,r"$N'=N+1$",16,color=C['teal'])
text(ax,240,271,r"$\bar z_{N'}=\bar z_N+(z-\bar z_N)/N'$",14,color=C['teal'])
box(ax,65,122,350,81,fc='#FBF5EA',ec=C['orange'],r=7)
text(ax,240,177,'无匹配：建立独立高度组',14,color=C['orange'])
text(ax,240,144,'不通过链式均值融合相邻踏面',12,color=C['muted'])
arrow(ax,[(415,435),(437,435),(437,163),(418,163)],color=C['orange'],dashed=True,lw=1)
for y,title,lines,col,bg in [
 (355,r'未成熟：$N<N_{\mathrm{mat}}$',['更新代表均值及实测范围','保留有界样本与到达顺序'],C['blue'],'#F0F5FB'),
 (143,r'成熟：$N=N_{\mathrm{mat}}$',['均值及统计样本数量冻结','释放样本列表；证据继续更新'],C['teal'],'#EFF8F3'),
]:
 box(ax,545,y,350,115,fc=bg,ec=col,r=7)
 text(ax,720,y+88,title,15,color=col)
 text(ax,720,y+52,lines[0],13)
 text(ax,720,y+23,lines[1],13)
arrow(ax,[(720,351),(720,264)],color=C['line'],lw=1.3)
text(ax,747,308,'达到阈值',12,color=C['muted'],ha='left')
for y,title,note,col in [
 (383,'表面记录','均值 / 范围 / 来源 / 最近命中',C['blue']),
 (254,'墙柱与射线证据','原始占据边界 / 连续自由区间',C['orange']),
 (125,'高通区间与物理节点','边界或证据变化后独立验收',C['teal']),
]:
 box(ax,1025,y,350,87,fc='white',ec=col,r=7)
 text(ax,1200,y+59,title,14,color=col)
 text(ax,1200,y+24,note,12.5)
 if y>125:arrow(ax,[(1200,y-3),(1200,y-39)],color=C['line'],lw=1.1)
text(ax,720,49,'当前实现为 Welford 形式的一阶均值更新，不维护二阶离差和或方差；成熟不等于通行或停车准入',12.5,color=C['muted'])
text(ax,720,21,'冻结均值不永久固定 G / C / U；实测范围、新表面、射线净空和节点依赖继续更新',12,color=C['muted'])
save(fig,'welford_update')

# Actual stopping disk vs. the arrival observer's near-range evidence disk.
fig,ax=canvas(1440,680)
for x,title,note in [
 (25,'（a）两圈采用不同判据','圆心为候选站位的水平位置'),
 (505,'（b）停车与观测分别准入','外圈通过不能弥补脚下缺测'),
 (985,'（c）按本次任务选用','纯导航不额外套用观测大圈'),
]:
 box(ax,x,100,430,544,fc='white',ec='#CED8E1',r=9,lw=1.2)
 text(ax,x+215,612,title,17)
 text(ax,x+215,577,note,12.5,color=C['muted'])
cx=240;cy=365
ax.add_patch(Circle((cx,cy),143,facecolor='#F3F0FA',edgecolor=C['violet'],ls='--',lw=1.7))
ax.add_patch(Circle((cx,cy),82,facecolor='#E5F3EB',edgecolor=C['teal'],lw=1.8))
ax.scatter([cx],[cy],s=85,color=C['ink'],edgecolor='white',lw=1,zorder=5)
text(ax,cx-18,cy-19,r'$\mathbf{v}$',15)
arrow(ax,[(cx,cy),(cx+82,cy)],color=C['teal'],lw=1.1)
text(ax,cx+45,cy+20,r'$R_{\mathrm{stop}}$',14,color=C['teal'])
arrow(ax,[(cx,cy),(cx,cy+143)],color=C['violet'],lw=1.1)
text(ax,cx+42,cy+112,r'$R_{\mathrm{obs}}$',14,color=C['violet'])
text(ax,240,189,'小圈：支撑 / 足迹冲突 / 停车误差',12.5,color=C['teal'])
text(ax,240,155,'大圈：近距盲区的观测证据',12.5,color=C['violet'])
text(ax,240,124,'两圈均按相交栅格检查',11.5,color=C['muted'])
for y,title,note,col,bg in [
 (439,'小圈缺测或已知冲突','拒绝停车；不以遮挡豁免脚下', '#A2534B','#FBF0ED'),
 (285,'小圈通过，大圈证据不足','可作纯导航停点；观测站位未通过',C['orange'],'#FCF5E9'),
 (131,'两圈通过，目标仍可能不可见','继续检查量程 / 视野 / 墙柱遮挡',C['teal'],'#EFF8F3'),
]:
 box(ax,539,y,362,107,fc=bg,ec=col,r=7)
 text(ax,720,y+73,title,14,color=col)
 text(ax,720,y+34,note,12)
for y,title,note,col in [
 (439,'纯导航 / 返航 / 临时推进','路线安全 + 小圈停车验收',C['blue']),
 (285,'到站观测 / 定向补扫','小圈 + 大圈 + 目标可见性',C['violet']),
 (131,'缓存与到点复查','局部证据 / 朝向 / 实际站位',C['teal']),
]:
 box(ax,1019,y,362,107,fc='white',ec=col,r=7)
 text(ax,1200,y+73,title,14,color=col)
 text(ax,1200,y+34,note,12.5)
arrow(ax,[(459,361),(497,361)],color=C['line'],lw=1.4)
arrow(ax,[(939,361),(977,361)],color=C['line'],lw=1.4)
text(ax,720,63,'小圈半径：机器人等效半径 + 安全余量 + 停车误差；大圈进一步考虑辅助地面雷达最小量程',12.5,color=C['muted'])
text(ax,720,35,'大圈检查观测证据，不要求圈内处处可行走；已知阻挡或遮蔽不向地图补写地面或自由空间',12,color=C['muted'])
text(ax,720,13,'概念示意：两圈可重合；不代替三维视场、实际遮挡、路径通行及最终停车反馈',11.5,color=C['muted'])
save(fig,'dual_disk_safety')

# Physical interval identity, sparse ownership and the snapshot hand-off.
fig,ax=canvas(1440,760)
for x,title,note in [
 (25,'（a）本列有序物理区间','区间序号 k 不等于存储地址 s'),
 (505,'（b）切片引用与稀疏块','32 × 32 块只组织存储'),
 (985,'（c）一致提交与导出','地图读写与消息整理分开'),
]:
 box(ax,x,105,430,615,fc='white',ec='#CED8E1',r=9,lw=1.2)
 text(ax,x+215,688,title,17)
 text(ax,x+215,650,note,12.5,color=C['muted'])
x0=143;x1=265
for lo,hi in [(233,255),(377,415),(563,585)]:
 ax.add_patch(Rectangle((x0-12,lo),x1-x0+24,hi-lo,facecolor=C['ink'],edgecolor='none'))
for lo,hi,name,col,bg in [(255,377,'$n^1$',C['blue'],'#E5EFFA'),(415,563,'$n^2$',C['teal'],'#E2F2EA')]:
 ax.add_patch(Rectangle((x0,lo),x1-x0,hi-lo,facecolor=bg,edgecolor='none'))
 mid=(lo+hi)/2;ax.scatter([(x0+x1)/2],[mid],s=80,color=col,edgecolor='white',lw=1,zorder=5)
 ax.plot([(x0+x1)/2,x1+21],[mid,mid],color=col,lw=1)
 text(ax,314,mid,name,16,color=col)
arrow(ax,[(86,224),(86,601)],color=C['line'],lw=1)
text(ax,86,619,'$z$',14,color=C['muted'])
ax.plot([110,356],[524,524],color=C['violet'],ls='--',lw=1.3)
text(ax,336,544,'$z_q$',14,color=C['violet'])
text(ax,240,189,'查询命中区间 → 引用物理节点',13,color=C['teal'])
text(ax,240,151,'实际 G / C / U 按节点保存',13,color=C['ink'])
text(ax,240,121,'节点高度不等于地址平面高度',11.5,color=C['muted'])
# Draw the actual 32-by-32 block, with 1024 separate cells.
gx=566;gy=321;d=9;grid_size=32
patches={(1,2):C['blue'],(2,2):C['blue'],(3,3):C['teal'],(4,4):C['teal'],(5,4):C['teal']}
marked={(4*i+di,4*j+dj):col for (i,j),col in patches.items()
        for di in range(4) for dj in range(4)}
for i in range(grid_size):
 for j in range(grid_size):
  col=marked.get((i,j),'#F1F4F7')
  ax.add_patch(Rectangle((gx+i*d,gy+j*d),d,d,facecolor=col,edgecolor='#BCCBD8',lw=.32))
# Emphasise every eight cells while retaining all 32 rows and columns.
for offset in range(0,grid_size+1,8):
 ax.plot([gx+offset*d]*2,[gy,gy+grid_size*d],color='#91A8BA',lw=.7)
 ax.plot([gx,gx+grid_size*d],[gy+offset*d]*2,color='#91A8BA',lw=.7)
text(ax,876,465,'32行',11.5,color=C['muted'],rotation=90)
text(ax,720,628,'块键 $(s,b_x,b_y)$',14,color=C['blue'])
text(ax,720,293,'空白格：没有因分配而获得已知性',12,color=C['muted'])
box(ax,541,153,358,104,fc='#F3F7FC',ec=C['blue'],r=7)
text(ax,720,230,'其他逻辑查询地址',13,color=C['blue'])
text(ax,720,196,'→ 本列有序索引 → 已有物理节点',12.5)
text(ax,720,168,'只引用，不复制 G / C / U',12,color=C['muted'])
text(ax,720,121,'32行 × 32列，共1024个单元',11.5,color=C['muted'])
box(ax,1013,350,374,266,fc='#F3F7FC',ec=C['blue'],r=7)
text(ax,1200,591,'地图锁内：写阶段',14,color=C['blue'])
for y,title,note in [(503,'观测融合与依赖更新','节点 / 代价 / 相关索引'),(382,'提交版本并取得独立快照','只更新变化块 / 变化列片段')]:
 box(ax,1030,y,340,70,fc='white',ec='#A4BED5',r=6)
 text(ax,1200,y+46,title,13,color=C['blue']);text(ax,1200,y+18,note,11.5)
arrow(ax,[(1200,500),(1200,455)],color=C['line'],lw=1.1)
arrow(ax,[(1200,347),(1200,291)],color=C['violet'],lw=1.3)
text(ax,1251,320,'释放地图锁',11.5,color=C['violet'],ha='left')
box(ax,1013,151,374,136,fc='#F6F2FA',ec=C['violet'],r=7)
text(ax,1200,258,'地图锁外：消息整理与发布',14,color=C['violet'])
text(ax,1200,216,'较频繁变化更新 / 低频完整快照',12.5)
text(ax,1200,179,'使用独立缓冲区，不读取活动数组',11.5,color=C['muted'])
arrow(ax,[(459,456),(497,456)],color=C['line'],lw=1.4)
arrow(ax,[(939,456),(977,456)],color=C['line'],lw=1.4)
text(ax,720,70,'每个区间一个物理节点；各列节点高度可不同；存储地址和查询引用不增加实测证据',13,color=C['muted'])
text(ax,720,40,'未变化导出片段继续复用；完整消息的拼接和传输仍随累计地图规模增长',12.5,color=C['muted'])
text(ax,720,15,'概念示意：区间高度、块内分布与处理耗时均不表示实验数据',11.5,color=C['muted'])
save(fig,'storage_and_commit')

# Current-height query, unknown-side membership and endpoint-driven updates.
fig,ax=canvas(1440,800)
for x,title,note in [
 (25,'（a）同一高度查询不同列','物理区间与节点中点分别保存'),
 (505,'（b）未知侧前沿与八邻接簇','先检查成员资格，再进行聚类'),
 (985,'（c）跨越端点才触发查询变化','新观测变化另行并入更新集合'),
]:
 box(ax,x,107,430,652,fc='white',ec='#CED8E1',r=9,lw=1.2)
 text(ax,x+215,727,title,17)
 text(ax,x+215,689,note,12.5,color=C['muted'])
arrow(ax,[(66,237),(66,636)],color=C['line'],lw=1)
text(ax,66,652,'$z$',14,color=C['muted'])
for cx,title in [(145,'列 A'),(258,'列 B'),(367,'列 C')]:
 text(ax,cx,644,title,13)
 if title=='列 A':
  spans=[(260,324,'#DDE9F6',C['blue']),(410,603,'#E0F1E8',C['teal'])]
 elif title=='列 B':spans=[(277,395,'#EDF1F5',C['muted'])]
 else:spans=[]
 for lo,hi,bg,col in spans:
  ax.add_patch(Rectangle((cx-30,lo),60,hi-lo,facecolor=bg,edgecolor=col,lw=.8))
  for y in [lo,hi]:ax.add_patch(Rectangle((cx-36,y-4),72,8,facecolor=C['ink'],edgecolor='none'))
  ax.scatter([cx],[(lo+hi)/2],s=55,color=col,edgecolor='white',lw=.6,zorder=5)
 if title=='列 C':
  ax.add_patch(Rectangle((cx-30,470),60,130,facecolor=C['ink'],edgecolor='none'))
  text(ax,cx,533,'占据',11,color='white')
ax.plot([86,416],[557,557],color=C['violet'],ls='--',lw=1.3)
text(ax,92,580,'$z_q$',15,color=C['violet'])
for x,y,line,col in [(145,221,'引用节点',C['teal']),(258,221,'当前未知',C['muted']),(367,221,'已知阻挡',C['ink'])]:
 text(ax,x,y,line,12.5,color=col)
text(ax,258,246,'旧节点保留',11,color=C['muted'])
text(ax,240,168,'未命中：不凭相近 G 判为已知',12.5,color=C['orange'])
text(ax,240,131,'命中节点仍需运动及停车验收',12,color=C['muted'])
# All plotted memberships are derived from the stated eight-neighbour rules.
known={(2,3),(3,3),(3,4),(8,6),(8,7),(9,7)}
obstacles={(10,4),(10,5)}
directions=[(dx,dy) for dx in (-1,0,1) for dy in (-1,0,1) if dx or dy]
cells={(i,j) for i in range(12) for j in range(10)}
frontier={p for p in cells-known-obstacles
 if any((p[0]+dx,p[1]+dy) in known for dx,dy in directions)
 and not any((p[0]+dx,p[1]+dy) in obstacles for dx,dy in directions)}
remaining=set(frontier);groups=[]
while remaining:
 group={min(remaining)};pending=list(group);remaining-=group
 while pending:
  x,y=pending.pop()
  near={(x+dx,y+dy) for dx,dy in directions}&remaining
  group|=near;remaining-=near;pending.extend(near)
 groups.append(group)
assert len(groups)==2
owners={p:i for i,g in enumerate(groups) for p in g}
gx=558;gy=310;d=27
for i,j in sorted(cells):
 col='#F0F3F6'
 if (i,j) in known:col='#70B29A'
 if (i,j) in obstacles:col=C['ink']
 if (i,j) in frontier:col=('#E2AE68','#A89BC8')[owners[i,j]]
 ax.add_patch(Rectangle((gx+i*d,gy+j*d),d,d,facecolor=col,edgecolor='white',lw=.7))
for i,j in [(9,5)]:
 px=gx+(i+.5)*d;py=gy+(j+.5)*d
 ax.plot([px-6,px+6],[py-6,py+6],color='#AA4E49',lw=1.6)
 ax.plot([px-6,px+6],[py+6,py-6],color='#AA4E49',lw=1.6)
# One example source-to-frontier contact and the candidate's 3-by-3 neighbourhood.
source=(3,4);target=(4,4)
ax.add_patch(Rectangle((gx+3*d,gy+3*d),3*d,3*d,fill=False,ec=C['blue'],lw=1.5,ls='--'))
arrow(ax,[(gx+3.5*d,gy+4.5*d),(gx+4.5*d,gy+4.5*d)],color=C['blue'],lw=1.3)
text(ax,gx+4.5*d,gy+6.45*d,r'$\mathcal{N}_8$',12,color=C['blue'])
text(ax,gx+2.5*d,gy+1.3*d,r'$\mathcal{K}_1$',14,color=C['orange'])
text(ax,gx+8.5*d,gy+8.8*d,r'$\mathcal{K}_2$',14,color=C['violet'])
text(ax,720,620,'来源格 → 未知侧成员',13,color=C['blue'])
for x,y,col,label in [(552,270,'#70B29A','实测来源'),(738,270,'#F0F3F6','其余未知'),(552,230,'#E2AE68','前沿簇1'),(738,230,'#A89BC8','前沿簇2'),(552,190,C['ink'],'已知阻挡')]:
 ax.add_patch(Rectangle((x,y-8),17,17,facecolor=col,edgecolor='#C5CFD8',lw=.5))
 text(ax,x+25,y+1,label,12,ha='left')
text(ax,802,190,'× 排除候选',11.5,color='#AA4E49')
text(ax,720,145,'来源均假定通过辅助几何筛选',11.5,color=C['muted'])
text(ax,720,121,'前沿显示高度取来源 G 的中位数',11.5,color=C['muted'])
# Independent endpoint example: only eta_2 and eta_3 lie in the swept height band.
box(ax,1020,555,360,90,fc='#F3F0FA',ec=C['violet'],r=7)
text(ax,1200,616,'查询高度变化',14,color=C['violet'])
text(ax,1200,578,r'$z_q(t-1)\ \longrightarrow\ z_q(t)$',16,color=C['violet'])
ax.add_patch(Rectangle((1087,405),200,101,facecolor='#EBF4EF',edgecolor='none'))
arrow(ax,[(1068,368),(1068,533)],color=C['line'],lw=1)
for y,label,owner in [(389,r'$\xi_1$','未跨越'),(443,r'$\xi_2$','列 p'),(488,r'$\xi_3$','列 r')]:
 ax.plot([1097,1229],[y,y],color=C['muted'],lw=1)
 text(ax,1124,y+14,label,12.5,color=C['muted'])
 text(ax,1315,y,owner,12,color=C['teal'] if y>400 else C['muted'])
text(ax,1190,523,'跨越带内事件',12,color=C['teal'])
arrow(ax,[(1200,364),(1200,335)],color=C['line'],lw=1.2)
for y,title,note in [(253,'更新相关列及边界输入','事件列 + 几何 / 证据变化列'),(137,'维护必要邻域与受影响簇','输入签名比较 → 八邻域检查')]:
 box(ax,1020,y,360,82,fc='white',ec=C['teal'],r=7)
 text(ax,1200,y+54,title,14,color=C['teal'])
 text(ax,1200,y+23,note,12)
 if y>140:arrow(ax,[(1200,y-3),(1200,y-33)],color=C['line'],lw=1.2)
text(ax,720,72,'查询线不是节点高度；未知侧的显示高度不写入 G；同一高度只维护一份共享前沿拓扑',13,color=C['muted'])
text(ax,720,42,'边界来源资格与完整足迹安全分开；大型簇分裂仍可能触发该簇的连通性检查',12.5,color=C['muted'])
text(ax,720,16,'规则示意：各面板高度不按比例对应，不表示实测地图或已验证导航路线',11.5,color=C['muted'])
save(fig,'query_and_frontiers')

# Candidate extraction, optical checks and bounded route comparison.
from matplotlib.patches import Wedge
fig,ax=canvas(1440,770)
for x,title,note in [
 (25,'（a）实测节点生成候选','2 m 局部范围，并预留停车余量'),
 (505,'（b）朝向、盲区与墙柱遮挡','可见收益是预测，不是新增实测'),
 (985,'（c）比较实际完整路线','示例假设两个候选观测收益相同'),
]:
 box(ax,x,103,430,624,fc='white',ec='#CED8E1',r=9,lw=1.2)
 text(ax,x+215,695,title,16.5)
 text(ax,x+215,659,note,12.5,color=C['muted'])
fx=240;fy=464
ax.add_patch(Circle((fx,fy),151,facecolor='#F5F7FA',edgecolor='#A6B7C7',lw=1.3))
ax.add_patch(Circle((fx,fy),128,fill=False,ec=C['blue'],lw=1.3,ls='--'))
for dx,dy in [(-16,-8),(-5,8),(7,-1),(18,12)]:
 ax.add_patch(Rectangle((fx+dx-5,fy+dy-5),10,10,facecolor=C['orange'],edgecolor='white',lw=.5))
text(ax,240,500,'目标前沿',12.5,color=C['orange'])
arrow(ax,[(fx,fy),(fx+151,fy)],color=C['muted'],lw=1)
text(ax,328,485,r'$R_{\mathrm{view}}$',13,color=C['muted'])
for x,y,name in [(151,393,r'$\mathbf{v}_1$'),(325,440,r'$\mathbf{v}_2$'),(260,352,r'$\mathbf{v}_3$')]:
 ax.scatter([x],[y],s=70,color=C['teal'],edgecolor='white',lw=1,zorder=5)
 text(ax,x+21,y-16,name,14,color=C['teal'])
ax.add_patch(Circle((151,393),24,fill=False,ec=C['teal'],lw=1.2))
text(ax,151,343,'停车范围',11.5,color=C['teal'])
ax.plot([325,341],[563,579],color='#A5554B',lw=1.8)
ax.plot([325,341],[579,563],color='#A5554B',lw=1.8)
text(ax,322,598,'未知位置不作站位',11.5,color='#A5554B')
text(ax,240,272,r'$R_{\mathrm{use}}<R_{\mathrm{view}}$',16,color=C['blue'])
text(ax,240,233,'按XY范围 + 有序G高度带索引',12.5)
text(ax,240,193,'去重物理站位，保留不同方位',12.5)
text(ax,240,153,'候选通过后仍需完整路线验收',12,color=C['muted'])
# A plan view of a 3-D sensor check. The upper green ray clears the wall.
sx=575;sy=405
ax.add_patch(Wedge((sx,sy),330,-32,32,facecolor='#EDF6F1',edgecolor='#A6CABA',lw=.9))
ax.add_patch(Wedge((sx,sy),49,-32,32,facecolor='#F6E7D0',edgecolor='#D8B685',lw=.8))
ax.scatter([sx],[sy],s=65,color=C['blue'],edgecolor='white',lw=.8,zorder=5)
text(ax,sx+7,sy-31,'传感器',11.5,color=C['blue'])
ax.add_patch(Rectangle((735,348),17,120,facecolor=C['ink'],edgecolor='none',zorder=5))
text(ax,745,324,'墙柱',12,color=C['ink'])
for x,y,col,name,tx,ty in [
 (824,536,C['teal'],'可见',849,552),
 (869,402,'#A5554B','被遮挡',868,375),
 (607,414,C['orange'],'近距盲区',650,485),
 (765,610,C['muted'],'视场外',830,611),
]:
 ax.scatter([x],[y],s=55,color=col,edgecolor='white',lw=.7,zorder=6)
 text(ax,tx,ty,name,11.5,color=col)
ax.plot([sx,824],[sy,536],color=C['teal'],lw=1.5,zorder=4)
ax.plot([sx,735],[sy,402],color='#A5554B',lw=1.3,ls='--',zorder=4)
ax.plot([752,869],[402,402],color='#A5554B',lw=1,ls=':',zorder=4)
text(ax,720,250,'量程 + 视场 + 实际高度遮挡',12.5,color=C['blue'])
text(ax,720,208,'物理前沿去重后计算可见数量',12.5)
text(ax,720,167,'示意视场不提供自由空间证据',12,color=C['muted'])
text(ax,720,130,'完整检查使用三维传感器姿态',11.5,color=C['muted'])
# A's Euclidean chord crosses a wall; its full route goes around the end.
start=(1055,360);a=(1218,360);b=(1090,570)
ax.add_patch(Rectangle((1140,285),22,220,facecolor=C['ink'],edgecolor='none',zorder=4))
ax.plot([start[0],a[0]],[start[1],a[1]],color=C['orange'],ls='--',lw=1.1,zorder=2)
route=[start,(1074,535),(1242,535),(1242,360),a]
ax.plot([p[0] for p in route],[p[1] for p in route],color=C['orange'],lw=2,zorder=3)
ax.plot([start[0],b[0]],[start[1],b[1]],color=C['teal'],lw=2,zorder=3)
for point,col,label,dx,dy in [(start,C['blue'],'当前位置',0,-32),(a,C['orange'],'A',27,-1),(b,C['teal'],'B',-23,20)]:
 ax.scatter([point[0]],[point[1]],s=65,color=col,edgecolor='white',lw=.8,zorder=5)
 text(ax,point[0]+dx,point[1]+dy,label,13,color=col)
text(ax,1268,458,'完整绕行',11.5,color=C['orange'])
text(ax,1095,619,'完整直达',12,color=C['teal'])
text(ax,1200,250,r'$d_E(A)<d_E(B),\quad L_A>L_B$',14,color=C['muted'])
box(ax,1021,133,358,85,fc='#EFF8F3',ec=C['teal'],r=7)
text(ax,1200,189,'收益相同时优先较低路线代价',13,color=C['teal'])
text(ax,1200,156,'长路线保留为后备，不人为截短',12,color=C['muted'])
text(ax,720,71,'实线：示意完整路线 / 可见视线；右图橙色虚线只表示欧氏距离，不是可执行路线',12.5,color=C['muted'])
text(ax,720,42,'绕行触发有限候选比较，不作为安全失败；缺测时的安全推进由统一导航处理',12.5,color=C['muted'])
text(ax,720,15,'概念示意：尺寸、视角、站位与路线均不表示实验测量或实际已验收结果',11.5,color=C['muted'])
save(fig,'observer_selection')

# Unified navigation logic, searched-node reuse and continuous execution.
fig,ax=canvas(1440,850)
for x,w,title,note in [(25,340,'（a）统一请求与起点','平层 / 上行 / 补扫 / 返航'),(395,580,'（b）完整优先与最大推进','共用累计地图与本轮搜索预算'),(1005,410,'（c）执行与下一次决策','中间参考点不逐点停车')]:
 box(ax,x,92,w,711,ec='#CED8E1',lw=1.1)
 text(ax,x+w/2,772,title,17)
 text(ax,x+w/2,733,note,12.5,color=C['muted'])

def nav_node(x,y,w,h,title,note,col=C['blue'],bg='#EFF5FB'):
 box(ax,x,y,w,h,fc=bg,ec=col,r=7,lw=1.2)
 text(ax,x+w/2,y+h*.66,title,14.5,color=col)
 if note:text(ax,x+w/2,y+h*.27,note,12)

nav_node(47,599,296,88,'实际起点 + 最终目标','地图版本 / 停车与任务约束')
arrow(ax,[(195,598),(195,557)],color=C['blue'])
nav_node(47,465,296,91,'起点准入','实测支撑与相关安全条件')
# Valid start enters complete search directly.
arrow(ax,[(343,510),(383,510),(383,649),(423,649)],color=C['blue'])
text(ax,365,544,'通过',11.5,color=C['blue'])
arrow(ax,[(195,464),(195,423)],color=C['orange'])
text(ax,244,444,'未通过',11.5,color=C['orange'])
nav_node(47,327,296,96,'盲区恢复单独准入','稳定四足 / 安全终点 / 无已知冲突',C['orange'],'#FBF6EE')
arrow(ax,[(195,327),(195,277)],color=C['orange'])
nav_node(47,181,296,96,'SCAN受限局部尝试','到达后重新验收起点',C['orange'],'#FBF6EE')
text(ax,195,139,'不虚构G，不记为已验收PCT连接',11.8,color=C['muted'])

nav_node(423,599,524,99,'优先搜索并验收完整路线','节点与连接 / 最终停车 / 必要观测条件')
arrow(ax,[(947,650),(1027,650)],color=C['teal'])
text(ax,989,674,'成功',12,color=C['teal'])
arrow(ax,[(685,598),(685,556)],color=C['orange'])
text(ax,818,578,'未得完整可执行路线',12,color=C['orange'])
nav_node(423,452,524,104,'保留搜索连通信息','父节点树 + 按当前地图验收的历史前段',C['orange'],'#FBF6EE')
arrow(ax,[(685,451),(685,408)],color=C['orange'])
nav_node(423,303,524,105,'按剩余距离排序，依次验收安全停点','停车 / 任务约束 / 最小位移 / 重复停点',C['orange'],'#FBF6EE')
arrow(ax,[(947,356),(984,356),(984,529),(1027,529)],color=C['orange'])
text(ax,978,391,'有解',11.5,color=C['orange'])
arrow(ax,[(685,302),(685,257)],color=C['muted'])
nav_node(423,150,524,107,'无可执行动作：分类处理','缺测补扫 / 预算重试 / 暂缓或更换目标',C['muted'],'#F5F7FA')
text(ax,685,116,'单一无进展目标不能长期堵住新任务',12,color=C['muted'])

nav_node(1027,605,366,91,'完整路径整条下发','原始A*几何 + 本次最终目标',C['teal'],'#EFF8F6')
nav_node(1027,484,366,91,'安全分段整条下发','回溯路径 + 本次临时停点',C['orange'],'#FBF6EE')
# The common execution lane is visually separated from the two route outputs.
arrow(ax,[(1394,650),(1403,650),(1403,420),(1376,420)],color=C['teal'],lw=1.3)
arrow(ax,[(1210,483),(1210,465)],color=C['orange'],lw=1.3)
nav_node(1044,374,332,91,'SCAN连续跟踪与停车反馈','平滑轨迹 / 零终速 / 实际稳定确认',C['violet'],'#F5F2FA')
arrow(ax,[(1210,373),(1210,341)],color=C['violet'])
nav_node(1027,235,366,106,'按执行结果更新任务','原目标到达：结算；临时到达：重规划',C['violet'],'#F5F2FA')
text(ax,1210,192,'必要时定向补扫，复查原拒绝条件',12,color=C['muted'])
text(ax,1210,151,'超时与实体不可达分别处理',12,color=C['muted'])
arrow(ax,[(1394,288),(1402,288),(1402,65),(408,65),(408,714),(685,714),(685,699)],color=C['violet'],dashed=True,lw=1.4)
text(ax,870,42,'实际停车位置 + 最新地图 → 下一轮完整规划',12.5,color=C['violet'])
text(ax,720,15,'逻辑示意：完整路线始终优先；分段只在完整不可执行时启用；图中不表示处理耗时',11.5,color=C['muted'])
save(fig,'unified_navigation')

fig,ax=canvas(1440,800)
for x,w,title,note in [(25,740,'（a）复用已搜索的父节点连接','完整路线不可得后，按剩余距离验收停点'),(795,620,'（b）一次提交整条参考路径','参考中间点与本次停车终点分别处理')]:
 box(ax,x,100,w,655,ec='#CED8E1',lw=1.1)
 text(ax,x+w/2,721,title,17)
 text(ax,x+w/2,682,note,12.5,color=C['muted'])
# Tree rooted on known support. The final target lies beyond the observed part.
box(ax,64,298,455,317,fc='#F3F8F5',ec='#D4E4D9',r=8,lw=.8)
box(ax,539,298,187,317,fc='#F2F3F6',ec='#CAD0D8',r=8,lw=.8)
text(ax,272,590,'已搜索的连通区域',13,color=C['teal'])
text(ax,631,590,'尚缺完整连接',12.5,color=C['muted'])
nodes={'s':(105,342),'p':(185,386),'q':(268,426),'b':(361,473),'a':(482,520),'r':(211,511),'c':(296,550),'d':(444,359),'e':(367,379),'g':(640,520)}
edges=[('s','p'),('p','q'),('q','b'),('b','a'),('p','r'),('r','c'),('q','e'),('e','d')]
for u,v in edges:
 a,b=nodes[u],nodes[v];ax.plot([a[0],b[0]],[a[1],b[1]],color='#A7B8B1',lw=1.3,zorder=2)
for key,(x,y) in nodes.items():
 if key=='g':continue
 ax.scatter([x],[y],s=54,color=C['muted'],edgecolor='white',lw=.8,zorder=4)
for key,label,dx,dy in [('s','实际起点',5,-29),('a','A：停车不合格',-7,32),('b','B：安全停点',-5,32)]:
 x,y=nodes[key];col=C['blue'] if key=='s' else C['orange'] if key=='a' else C['teal']
 ax.scatter([x],[y],s=88,color=col,edgecolor='white',lw=1,zorder=6)
 text(ax,x+dx,y+dy,label,12.5,color=col)
ax.scatter([640],[520],s=140,marker='*',color=C['violet'],edgecolor='white',lw=.7,zorder=6)
text(ax,640,553,'原最终目标',12.5,color=C['violet'])
ax.add_patch(Circle(nodes['a'],28,fill=False,ec=C['orange'],ls='--',lw=1.2))
ax.plot([493,509],[502,518],color=C['orange'],lw=1.7,zorder=7)
ax.plot([493,509],[518,502],color=C['orange'],lw=1.7,zorder=7)
for key in ['a','b']:
 p=nodes[key];ax.plot([p[0],640],[p[1],520],color=C['violet'],lw=1.1,ls='--',zorder=1)
# The accepted prefix ends at B, not at A or the unknown final goal.
route=[nodes[k] for k in ['s','p','q','b']]
ax.plot([p[0] for p in route],[p[1] for p in route],color=C['teal'],lw=3.0,zorder=5)
text(ax,396,268,r'$d_g(A)<d_g(B)$',16,color=C['violet'])
text(ax,396,227,'先验收A，失败后继续检查B',14,color=C['teal'])
text(ax,396,187,'选中B → 沿父节点回溯 → 整段执行',13)
text(ax,396,142,'最大推进受搜索、停车验收与预算共同限制',12.5,color=C['muted'])

# An ordered list is sent once; SCAN does not stop at each list element.
box(ax,828,539,554,86,fc='#EFF5FB',ec=C['blue'],r=7)
text(ax,1105,595,'一次请求：reference_points + 本次终点',14,color=C['blue'])
text(ax,1105,562,'目标ID / 尝试ID / 到达容差',12.5)
route=[(858,424),(918,439),(977,473),(1042,467),(1104,420),(1187,415),(1295,454)]
ax.plot([p[0] for p in route],[p[1] for p in route],color=C['blue'],lw=2,zorder=3)
for p in route[:-1]:ax.scatter([p[0]],[p[1]],s=42,color='white',edgecolor=C['blue'],lw=1.1,zorder=4)
ax.scatter([1295],[454],s=93,color=C['violet'],edgecolor='white',lw=1,zorder=5)
text(ax,860,394,'本次起点',11.5,color=C['blue'])
text(ax,1050,509,'中间点：约束几何，不逐点停车',12.8,color=C['blue'])
text(ax,1290,495,'本次终点',12.5,color=C['violet'])
arrow(ax,[(1105,537),(1105,516)],color=C['blue'],lw=1.3)
nav_y=281
box(ax,828,nav_y,554,79,fc='#F5F2FA',ec=C['violet'],r=7)
text(ax,1105,nav_y+52,'SCAN连续轨迹 → 零速停车 → 稳定回执',13.5,color=C['violet'])
text(ax,1105,nav_y+22,'局部样条终点不等于本次任务终点',12.5)
arrow(ax,[(1105,388),(1105,362)],color=C['violet'],lw=1.3)
text(ax,1105,238,'完整路线：本次终点 = 原任务目标',13,color=C['teal'])
text(ax,1105,200,'分段路线：本次终点 = 安全临时停点',13,color=C['orange'])
text(ax,1105,149,'临时到达后，继续规划原目标',12.5,color=C['muted'])
text(ax,720,67,'左图：灰边为父节点连接，绿线为选中的安全前段；紫色虚线只用于剩余距离比较',12.5,color=C['muted'])
text(ax,720,39,'右图：导航端组织任务，SCAN负责连续执行与实际停车；中间参考点没有独立停车回执',12.5,color=C['muted'])
text(ax,720,14,'概念示意：图中距离、树结构与轨迹均非实验记录，不声称全局最优或连续运动已验收',11.5,color=C['muted'])
save(fig,'maximum_progress_execution')

# Lazy interval access, shared physical identity and local measured connections.
fig,ax=canvas(1440,820)
for x,title,note in [
 (25,'（a）切片引用共享物理状态','同一XY列，不同引用不复制地面'),
 (505,'（b）相邻踏面的局部连接','地址不同，仍按真实支撑验收'),
 (985,'（c）按需展开与搜索信息保留','完整优先，失败后复用父节点关系'),
]:
 box(ax,x,100,430,676,ec='#CED8E1',lw=1.1)
 text(ax,x+215,742,title,16.5)
 text(ax,x+215,704,note,12.2,color=C['muted'])

# One XY column, two physical passages; two cut heights resolve the lower one.
x0=114;x1=236
for lo,hi,col in [(325,535,'#E3F1EC'),(580,636,'#EAF2FC')]:
 ax.add_patch(Rectangle((x0,lo),x1-x0,hi-lo,facecolor=col,edgecolor='#B9CFC5',lw=.7))
for lo,hi in [(308,325),(535,580),(636,649)]:
 ax.add_patch(Rectangle((x0-9,lo),x1-x0+18,hi-lo,facecolor=C['ink'],edgecolor='none'))
arrow(ax,[(73,293),(73,662)],color=C['line'],lw=1)
text(ax,73,675,'$z$',14,color=C['muted'])
for y,label in [(377,r'$s_a$'),(486,r'$s_b$')]:
 ax.plot([96,285],[y,y],color=C['blue'],ls='--',lw=1.2)
 text(ax,308,y,label,14,color=C['blue'])
ax.scatter([175],[430],s=84,color=C['teal'],edgecolor='white',lw=.8,zorder=5)
text(ax,175,454,r'$n_1$',15,color=C['teal'])
ax.scatter([175],[608],s=70,color=C['blue'],edgecolor='white',lw=.8,zorder=5)
text(ax,286,610,r'$n_2$：独立支撑',12,color=C['blue'])
arrow(ax,[(285,377),(345,377),(345,430),(241,430)],color=C['blue'],lw=1.2)
arrow(ax,[(285,486),(345,486),(345,430)],color=C['blue'],lw=1.2)
text(ax,372,430,'引用',11.5,color=C['blue'])
box(ax,54,166,372,95,fc='#EFF8F6',ec=C['teal'],r=7)
text(ax,240,231,r'$(i,j,\mathrm{id}_{G})$',16,color=C['teal'])
text(ax,240,194,'共享 g / 父节点 / 访问记录',12.5)
text(ax,240,130,'切片地址 ≠ 节点高度 ≠ 支撑身份',12,color=C['muted'])

# A storage query at s is above the lower support but below the higher tread.
ga=323;gb=366;ua=596;ub=626;xa=583;xb=776;cw=74
for x,g,u,col in [(xa,ga,ua,C['blue']),(xb,gb,ub,C['teal'])]:
 ax.add_patch(Rectangle((x,g),cw,u-g,facecolor='#E3F1EC',edgecolor='#B9CFC5',lw=.8))
 ax.add_patch(Rectangle((x-5,g-16),cw+10,16,facecolor=C['ink'],edgecolor='none'))
 ax.plot([x-5,x+cw+5],[u,u],color=col,lw=1.5)
 ax.scatter([x+cw/2],[(g+u)/2],s=65,color=col,edgecolor='white',lw=.8,zorder=5)
text(ax,xa+cw/2,285,'踏面A',12.5,color=C['blue'])
text(ax,xb+cw/2,285,'踏面B',12.5,color=C['teal'])
for y,label in [(344,'查询地址 s'),(525,'查询地址 s+1')]:
 ax.plot([548,899],[y,y],color=C['violet'],ls='--',lw=1.15)
 text(ax,720,y+18,label,11.5,color=C['violet'])
ax.plot([xb+24,xb+50],[332,356],color=C['orange'],lw=1.6,zorder=6)
ax.plot([xb+24,xb+50],[356,332],color=C['orange'],lw=1.6,zorder=6)
ax.add_patch(Rectangle((689,gb),40,ua-gb,facecolor='#BBDCD2',edgecolor=C['teal'],alpha=.55,lw=.8))
text(ax,710,480,'共\n同\n净\n空',12,color=C['teal'])
# Local height gap; neither storage address spacing nor midpoint separation.
ax.plot([862,879],[ga,ga],color=C['orange'],lw=1)
ax.plot([862,879],[gb,gb],color=C['orange'],lw=1)
ax.plot([872,872],[ga,gb],color=C['orange'],lw=1)
text(ax,899,ga-18,r'$|\Delta G|$',13,color=C['orange'])
text(ax,720,241,r'$|G_B-G_A|\leq h_{\mathrm{step}}$',15,color=C['orange'])
text(ax,720,198,r'$\min(U_A,U_B)-\max(G_A,G_B)\geq h_{\min}$',12.7,color=C['teal'])
text(ax,720,151,'同时要求节点通行状态有效',12.5)
text(ax,720,120,'只示意局部邻接，不表示任意层枚举',11.5,color=C['muted'])

box(ax,1018,558,364,96,fc='#EFF5FB',ec=C['blue'],r=7)
text(ax,1200,622,'在线地图访问器',15,color=C['blue'])
text(ax,1200,584,'仅读取需要的节点与缓存记录',12.5)
arrow(ax,[(1200,557),(1200,528)],color=C['blue'],lw=1.2)
points={'s':(1041,359),'a':(1103,407),'b':(1174,448),'c':(1241,486),'d':(1131,508),'e':(1226,378),'g':(1341,489)}
for u,v in [('s','a'),('a','b'),('b','c'),('a','d'),('b','e')]:
 p,q=points[u],points[v];ax.plot([p[0],q[0]],[p[1],q[1]],color='#8CA5B5',lw=1.5,zorder=2)
for key,(x,y) in points.items():
 if key=='g':continue
 ax.scatter([x],[y],s=57,color=C['blue'] if key=='s' else C['teal'],edgecolor='white',lw=.8,zorder=4)
ax.scatter([1341],[489],s=113,marker='*',color=C['violet'],edgecolor='white',lw=.8,zorder=5)
ax.plot([1241,1341],[486,489],color=C['violet'],ls='--',lw=1.15)
text(ax,1053,329,'起点',12,color=C['blue'])
text(ax,1340,522,'目标提示',12,color=C['violet'])
text(ax,1220,336,'虚线不构成可通行连接',11.7,color=C['muted'])
for y,title,note,col,bg in [(232,'完整成功：沿父节点回溯','终点停车与任务条件由统一导航验收',C['teal'],'#EFF8F6'),(124,'完整失败：保留连通信息','交由同一最大推进规则选择安全停点',C['orange'],'#FBF6EE')]:
 box(ax,1018,y,364,82,fc=bg,ec=col,r=7)
 text(ax,1200,y+54,title,13.5,color=col)
 text(ax,1200,y+22,note,11.7)
text(ax,720,68,'物理节点决定状态身份；真实G和U决定局部连接；索引步长与通行代价共同参与A*排序',12.5,color=C['muted'])
text(ax,720,40,'地图规划缓存可跨请求复用；父节点树主要用于本次搜索，不自动成为跨版本增量搜索树',12.3,color=C['muted'])
text(ax,720,14,'概念示意：区间、切片地址和树结构均非实验记录，不声称完备性、全局最优或连续轨迹已验收',11.5,color=C['muted'])
save(fig,'online_interval_astar')

print('Generated thirty-nine figure assets (PDF/SVG/PNG × 13).')
