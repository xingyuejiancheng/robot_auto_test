uniform vec3 eye;
uniform vec3 sun;
uniform vec3 tug;
uniform vec3 jet;
uniform mat4 light;
uniform sampler2DShadow depthMap;
uniform sampler2D noiseTex;
in vec3 w;
in vec3 n;
in vec3 color;
flat in int kind;
out vec4 frag;
float noise2d(vec2 p) {
    return textureLod(noiseTex, p/256., 0.).r;
}
vec3 haze = vec3(.849,.887,.935);
vec3 sky(vec3 dir) {
    float f = smoothstep(-.12, .65, dir.z);
    vec3 base = mix(vec3(.75,.84,.93),vec3(.12,.40,.78),sqrt(f));
    float spot = max(0., dot(sun,dir));
    vec2 uv = dir.xy/(.03+max(0.,dir.z)) * vec2(1.6,3.);
    float clouds = noise2d(uv)*.58 + noise2d(uv*2.2)*.24 +
                   noise2d(uv*5.3)*.12 + noise2d(uv*11.2)*.06;
    base = mix(base, vec3(.99,.991,1.), smoothstep(.52,.74,clouds)*.84*smoothstep(.015,.22,dir.z));
    return base + vec3(.97,.87,.61)*(.12*pow(spot,9.)+.64*pow(spot,380.));
}
float sunlight(vec3 N) {
    vec3 coord = (light*vec4(w+N*.022,1.)).xyz*.5+.5;
    float r = max(abs(coord.x-.5),abs(coord.y-.5));
    if (r>.498) return 1.;
    coord.z -= .00039;
    vec2 d = 0.65/vec2(textureSize(depthMap,0));
    vec2 e = vec2(-d.x,d.y);
    float s = (texture(depthMap,coord+vec3(d,0.))+texture(depthMap,coord-vec3(d,0.))
              +texture(depthMap,coord+vec3(e,0.))+texture(depthMap,coord-vec3(e,0.)))*.25;
    return mix(s,1.,smoothstep(.42,.496,r));
}
float under(vec3 ref, vec2 size, float origin) {
    vec2 p=w.xy-ref.xy,dir=vec2(cos(ref.z),sin(ref.z));
    vec2 q=vec2(dot(p,dir)-origin,dot(p,vec2(-dir.y,dir.x)))/size;
    return exp(-dot(q,q));
}
void main() {
    vec3 V = eye-w;
    float range=length(V);
    V/=range;
    if(kind==6) {
        frag=vec4(sky(-V),1.);
        return;
    }
    vec3 N=normalize(n);
    vec3 base=color;
    float sh = sunlight(N);
    float nl = max(dot(N,sun),0.);
    float up = N.z*.5+.5;
    float contact=1.;
    if(kind>=2 && kind<=4) {
        vec2 p=w.xy;
        float grain=mix(noise2d(p*14.),.5,smoothstep(18.,65.,range));
        float variations=.86+.065*noise2d(p*.24)+.066*noise2d(p*.9)+.095*grain;
        if(kind==2) {
            vec2 uv=(p+vec2(2.23,1.54))/vec2(5.8,5.8);
            float variation=noise2d(floor(uv)*13.19);
            vec2 aa=max(fwidth(uv),vec2(.0001));
            vec2 d=abs(fract(uv+.5)-.5);
            vec2 seam=1.-smoothstep(vec2(0.),.003+aa,d);
            float v=max(seam.x*min(1.,.004/aa.x),seam.y*min(1.,.004/aa.y));
            variations*=.91+.13*variation;
            variations*=1.-v*.62;
            float lanes=abs(mod(p.y+27.,54.)-27.);
            float streaks=abs(lanes-3.9);
            variations*=1.-.16*exp(-streaks*streaks*1.75)*(.3+.7*noise2d(vec2(p.x*.1,p.y*4.)));
        }
        if(kind==4) variations*=.80+.29*noise2d(p*.035);
        base*=variations;
    }
    if(w.z<.1) {
        contact=1.-.38*under(tug,vec2(3.,1.47),1.)-.24*under(jet,vec2(14.,3.1),-13.);
        if(kind==0)base*=.9+.14*noise2d(w.xy*5.);
    } else {
        contact=.72+.28*smoothstep(0.,1.8,w.z);
    }
    vec3 ambient=mix(vec3(.47,.46,.47),vec3(.62,.685,.755),up);
    vec3 diffuse=ambient*base+vec3(1.,.914,.788)*base*(.51*nl*sh);
    float reflected=max(dot(N,normalize(V+sun)),0.);
    float rim=pow(1.-max(dot(V,N),0.),4.);
    vec3 surface=(diffuse + vec3(1.,.95,.91)*sh*.105*pow(reflected,48.) + .043*rim)*contact;
    if(kind==1) {
        vec3 reflectedSky=sky(reflect(-V,N));
        surface=mix(base*vec3(.83,.96,1.07),reflectedSky,.17+.44*rim)+sh*.37*pow(reflected,150.);
        if(w.x>36.)surface*=.8+.2*sh;
    }
    if(kind==5)surface=color;
    float fog=1.-exp(-.00155*range-.000006*range*range);
    frag=vec4(mix(surface,haze,fog),1.);
}
