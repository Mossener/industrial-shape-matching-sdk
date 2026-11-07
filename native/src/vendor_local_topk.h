#pragma once
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <limits>

// Four independent scalar byte-table scores amortize feature address setup.
// Every feature, local position and ordered candidate remains evaluated exactly.
CVP_API
#if defined(__GNUC__)
__attribute__((optimize("no-tree-vectorize")))
#endif
int cvp_vendor_local_topk_v1(const uint8_t* code,int code_length,int width,int height,
  const uint8_t* weights,int weights_length,const int32_t* weight_rows,const int32_t* dx,const int32_t* dy,int count,
  const int32_t* hit_x,const int32_t* hit_y,int hits,int wanted,
  int min_x,int max_x,int min_y,int max_y,int32_t* output,int output_length)
{
  if(!code||!weights||!weight_rows||!dx||!dy||!hit_x||!hit_y||!output
      ||count<1||count>4096||hits<1||hits>512||wanted<1||wanted>512
      ||width<1||height<1||int64_t(width)*height>code_length
      ||output_length<int64_t(std::min(wanted,hits))*3)return -1;
  constexpr int64_t low=std::numeric_limits<int32_t>::min(),high=std::numeric_limits<int32_t>::max();
  int offsets[4096],lo_x=dx[0],hi_x=dx[0],lo_y=dy[0],hi_y=dy[0];
  const uint8_t* tables[4096];
  uint8_t safe_weights[256*256];
  const bool sanitized=count<=256;
  // Validate the complete contract before touching caller output.
  for(int k=0;k<count;k++){
    const int64_t row=int64_t(dy[k])*width,offset=row+dx[k];
    if(weight_rows[k]<0||int64_t(weight_rows[k])+180>weights_length
        ||row<low||row>high||offset<low||offset>high)return -1;
    offsets[k]=int(offset);
    lo_x=std::min(lo_x,dx[k]);hi_x=std::max(hi_x,dx[k]);
    lo_y=std::min(lo_y,dy[k]);hi_y=std::max(hi_y,dy[k]);
  }
  for(int j=0;j<hits;j++){
    if(int64_t(hit_x[j])-2<low||int64_t(hit_x[j])+2>high
        ||int64_t(hit_y[j])-2<low||int64_t(hit_y[j])+2>high)return -1;
  }
  for(int k=0;k<count;k++){
    if(sanitized){
      std::memcpy(safe_weights+256*k,weights+weight_rows[k],180);
      std::memset(safe_weights+256*k+180,0,76);
      tables[k]=safe_weights+256*k;
    }else tables[k]=weights+weight_rows[k];
  }
  int kept=0;
  for(int j=0;j<hits;j++){
    const int x0=std::max(min_x,hit_x[j]-2),x1=std::min(max_x,hit_x[j]+2);
    const int y0=std::max(min_y,hit_y[j]-2),y1=std::min(max_y,hit_y[j]+2);
    int best=-1,bx=hit_x[j],by=hit_y[j];
    if(x0<=x1&&y0<=y1){
      const bool inside=int64_t(x0)+lo_x>=0&&int64_t(x1)+hi_x<width
        &&int64_t(y0)+lo_y>=0&&int64_t(y1)+hi_y<height;
      // Wide loop counters handle legal endpoints at INT_MAX without ++ overflow.
      for(int64_t y=y0;y<=y1;y++){
        int64_t x=x0;
        if(inside&&sanitized)for(;x+3<=x1;x+=4){
          int a=0,b=0,c=0,d=0;const int64_t center=y*width+x;
          for(int k=0;k<count;k++){
            const uint8_t* p=code+(center+offsets[k]);const uint8_t* t=tables[k];
            a+=t[p[0]];b+=t[p[1]];c+=t[p[2]];d+=t[p[3]];
          }
          if(a>best){best=a;bx=int(x);by=int(y);}if(b>best){best=b;bx=int(x+1);by=int(y);}
          if(c>best){best=c;bx=int(x+2);by=int(y);}if(d>best){best=d;bx=int(x+3);by=int(y);}
        }
        for(;x<=x1;x++){
          int sum=0;
          if(inside){
            const int64_t center=y*width+x;
            if(sanitized)for(int k=0;k<count;k++)sum+=tables[k][code[center+offsets[k]]];
            else for(int k=0;k<count;k++){unsigned c=code[center+offsets[k]];if(c<180)sum+=tables[k][c];}
          }else{
            for(int k=0;k<count;k++){
              const int64_t xx=x+dx[k],yy=y+dy[k];
              if(xx>=0&&xx<width&&yy>=0&&yy<height){unsigned c=code[yy*width+xx];if(c<180)sum+=tables[k][c];}
            }
          }
          if(sum>best){best=sum;bx=int(x);by=int(y);}
        }
      }
    }
    bool duplicate=false;
    for(int i=0;i<kept;i++){
      const int64_t difference_x=int64_t(bx)-output[i*3+1],difference_y=int64_t(by)-output[i*3+2];
      if(difference_x>=-2&&difference_x<=2&&difference_y>=-2&&difference_y<=2){duplicate=true;break;}
    }
    if(!duplicate){output[kept*3]=best;output[kept*3+1]=bx;output[kept*3+2]=by;kept++;}
    if(kept>=wanted)break;
  }
  return kept;
}
