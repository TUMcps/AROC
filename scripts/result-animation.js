// Recorded MATLAB geometry and trajectories. No solver runs in the browser.
(() => {
  const ns='http://www.w3.org/2000/svg';
  const svgNode=(tag,attrs={})=>{const n=document.createElementNS(ns,tag); for(const [k,v] of Object.entries(attrs)) n.setAttribute(k,v); return n;};
  const axisNotation = /(^| )([A-Za-z])(?:_([A-Za-z]|\d+)|([₀-₉]+))?( (?:−|\+) \d+(?:\.\d+)?)?(?= |$)/;
  function mathItalic(letter) {
    if (letter === 'h') return 'ℎ';
    const code = letter.charCodeAt(0);
    return String.fromCodePoint(code >= 97 ? 0x1d44e + code - 97 : 0x1d434 + code - 65);
  }
  function axisLabel(label, attrs) {
    const axis = svgNode('text', {class:'animation-axis-label', 'text-anchor':'middle', 'aria-label':label, ...attrs});
    const match = axisNotation.exec(label);
    if (!match) {
      axis.textContent = label;
      return axis;
    }
    const [notation, space, variable, explicitIndex, subdigits, offset] = match;
    const math = svgNode('tspan', {class:'animation-axis-math'});
    math.append(document.createTextNode(mathItalic(variable)));
    const indexText = subdigits?.replace(/[₀-₉]/g, digit => String(digit.charCodeAt(0) - 0x2080))
      ?? explicitIndex?.replace(/[A-Za-z]/g, mathItalic);
    if (indexText) {
      const index = svgNode('tspan', {class:'animation-axis-subscript'});
      index.textContent = indexText;
      math.append(index);
    }
    if (offset) math.append(document.createTextNode(offset));
    axis.append(document.createTextNode(label.slice(0, match.index) + space), math,
      document.createTextNode(label.slice(match.index + notation.length)));
    return axis;
  }
  // Saved samples and reachable sets are ordered by time.
  function countThroughTime(entries, time) {
    let first = 0;
    let last = entries.length;
    while (first < last) {
      const middle = Math.floor((first + last) / 2);
      if (entries[middle].time <= time + 1e-9) first = middle + 1;
      else last = middle;
    }
    return first;
  }
  function highlightEnvelope(envelope, active) {
    envelope.setAttribute('fill-opacity', active ? '.25' : '.05');
    envelope.setAttribute('stroke-opacity', active ? '1' : '.72');
    envelope.setAttribute('stroke-width', active ? '1.8' : '1.1');
  }
  const reduced=matchMedia('(prefers-reduced-motion: reduce)');
  const desktop=matchMedia('(min-width: 992px)');
  const chartWidth=760, chartHeight=450;
  const plot={left:152,right:712,top:34,bottom:348};
  // SVG coordinates scale with the panel. Keep desktop axis text readable in
  // both full-width plots and the narrower example previews.
  const axisObserver=typeof ResizeObserver==='function' ? new ResizeObserver(entries=>{
    for (const {target} of entries) {
      const {width,height}=target.getBoundingClientRect();
      const scale=Math.min(width/chartWidth,height/chartHeight);
      if (scale>0) target.style.setProperty('--axis-size-scale',Math.min(1/scale,2.6));
    }
  }) : null;
  const normalPlaybackMs=10000;
  const previewLoaders=new WeakMap();
  let previewObserver;
  document.querySelectorAll('.result-animation').forEach(host=>{
    const poster=host.querySelector('img');
    const plotContainer=host.querySelector('.feature-animation-link')||host;
    const autoplay=host.dataset.autoplay==='true';
    const preview=host.dataset.preview==='true';
    const requestedRate=Number(host.dataset.playbackRate);
    const previewRate=Number.isFinite(requestedRate)&&requestedRate>0?requestedRate:1;
    let frame, playing=false, visible=false, progress=0, origin=0, start=0, ready=false, loading=false;
    let loopHoldMs=1000, loopDeadline=0, holdRemaining=0;
    // A temporary visibility pause must not cancel the requested playback.
    let playRequested=autoplay, motionOverride=false;
    const panel=document.createElement('div'); panel.className='animation-panel';
    const controls=document.createElement('div'); controls.className='animation-controls';
    const play=document.createElement('button'); play.type='button'; play.className='btn btn-primary'; play.textContent='Play';
    const reset=document.createElement('button'); reset.type='button'; reset.className='btn btn-outline-primary'; reset.textContent='Reset';
    const seek=document.createElement('input'); seek.type='range'; seek.min=0; seek.max=1000; seek.step=1; seek.value=0; seek.setAttribute('aria-label','Animation position');
    const speed=document.createElement('select'); speed.setAttribute('aria-label','Playback speed');
    speed.setAttribute('title',`At 1×, the animation runs for ${normalPlaybackMs / 1000} seconds before the final pause.`);
    for(const rate of [.5,1,2]){const option=document.createElement('option'); option.value=rate;option.textContent=rate+'×';option.selected=rate===1;speed.append(option);}
    const output=document.createElement('output'); output.className='animation-time';
    output.setAttribute('aria-live','off');
    function showTime(label) {
      if (output.textContent === label) return;
      output.textContent = label;
      seek.setAttribute('aria-valuetext', label);
    }
    const loop=document.createElement('input');loop.type='checkbox';loop.checked=true;loop.setAttribute('aria-label','Loop animation');
    const loopLabel=document.createElement('label');loopLabel.className='animation-loop';loopLabel.append(loop,document.createTextNode('Loop'));
    controls.append(play);
    if(!preview)controls.append(reset,speed,loopLabel,output,seek);
    const errorMessage=document.createElement('p');
    errorMessage.className='animation-error';
    errorMessage.setAttribute('role','status');
    errorMessage.textContent='Showing the saved result because the animation could not load.';
    let draw=()=>{};
    const pause=(preserveHold=false)=>{
      if (!preserveHold) holdRemaining=0;
      else if (loopDeadline) holdRemaining=Math.max(0,loopDeadline-performance.now());
      playing=false;loopDeadline=0;cancelAnimationFrame(frame);play.textContent='Play';play.setAttribute('aria-pressed','false');
    };
    const paint=p=>{progress=Math.max(0,Math.min(1,p));seek.value=Math.round(progress*1000);draw(progress);};
    const tick=now=>{
      if(!playing)return;
      const rate=preview?previewRate:Number(speed.value);
      if(!loopDeadline)paint(origin+(now-start)/normalPlaybackMs*rate);
      if(progress>=1){
        if(!loop.checked){playRequested=false;pause();return;}
        // Show the final set and trajectory before starting a new loop.
        if(!loopDeadline)loopDeadline=now+loopHoldMs;
        if(now>=loopDeadline){paint(0);origin=0;start=now;loopDeadline=0;}
      }
      frame=requestAnimationFrame(tick);
    };
    const resume=()=>{
      if(!ready||playing)return;
      const now=performance.now();
      if(progress>=1){
        if(holdRemaining>0&&loop.checked)loopDeadline=now+holdRemaining;
        else paint(0);
      }
      holdRemaining=0;
      playing=true;origin=progress;start=now;play.textContent='Pause';play.setAttribute('aria-pressed','true');frame=requestAnimationFrame(tick);
    };
    const syncPlayback=()=>{if(playRequested&&ready&&visible&&!document.hidden&&(!reduced.matches||motionOverride))resume();else pause(playRequested);};
    play.addEventListener('click',()=>{playRequested=!playing;if(playRequested)motionOverride=true;syncPlayback();});
    reset.addEventListener('click',()=>{playRequested=false;pause();paint(0);});
    seek.addEventListener('input',()=>{playRequested=false;pause();paint(Number(seek.value)/1000);});
    speed.addEventListener('change',()=>{if(playing){origin=progress;start=performance.now();}});
    document.addEventListener('visibilitychange',syncPlayback);
    reduced.addEventListener('change',()=>{motionOverride=false;syncPlayback();});
    function showSavedResult() {
      pause();
      ready=false;
      host.dataset.state='error';
      host.setAttribute('aria-busy','false');
      host.removeAttribute('aria-describedby');
      panel.hidden=true;
      controls.hidden=true;
      if(poster)poster.hidden=false;
      host.append(errorMessage);
    }
    async function load(){
      if (ready || loading) return;
      const url=host.dataset.source;
      loading=true;host.dataset.state='loading';
      host.setAttribute('aria-busy','true');
      errorMessage.remove();
      play.disabled=true;seek.disabled=true;reset.disabled=true;
      try{
        const response=await fetch(url);if(!response.ok)throw Error('data');
        const data=await response.json();
        if(!data.title||!Array.isArray(data.times)||data.times.length<2)throw Error('schema');
        if(Number.isFinite(data.loopHoldMs)&&data.loopHoldMs>=0)loopHoldMs=data.loopHoldMs;
        panel.replaceChildren();panel.hidden=false;controls.hidden=false;
        host.setAttribute('role','group');host.setAttribute('aria-label',data.title+' animation');
        const heading=document.createElement('p');heading.className='animation-caption';heading.textContent=data.title;
        let frameImage;
        if(data.frames){
          const image=document.createElement('img');image.alt=data.title+' — recorded snapshot';panel.append(image);
          frameImage=image;
          const frameBase = new URL(url, location.href);
          const frameUrls = data.frames.map(file => new URL(file, frameBase).href);
          let frameIndex = -1;
          draw = p => {
            const index = Math.min(frameUrls.length - 1, Math.floor(p * frameUrls.length));
            if (index === frameIndex) return;
            const firstFrame = frameIndex === -1;
            frameIndex = index;
            image.src = frameUrls[index];
            showTime(`t = ${data.times[index].toFixed(2)} s · snapshot ${index + 1}/${frameUrls.length}`);
            if (firstFrame && preview && desktop.matches && !reduced.matches) {
              for (const [otherIndex, frameUrl] of frameUrls.entries()) {
                if (otherIndex === index) continue;
                const upcoming = document.createElement('img');
                upcoming.fetchPriority = 'low';
                upcoming.src = frameUrl;
              }
            }
          };
        }else{
          const svg=svgNode('svg',{viewBox:`0 0 ${chartWidth} ${chartHeight}`,role:'img','aria-label':data.title});
          const description=svgNode('desc');
          description.textContent=`Horizontal axis ${data.xLabel}. Vertical axis ${data.yLabel}.`;
          svg.append(description);
          const [xmin,xmax,ymin,ymax]=data.bounds;
          const X=x=>plot.left+(x-xmin)/(xmax-xmin)*(plot.right-plot.left);
          const Y=y=>plot.bottom-(y-ymin)/(ymax-ymin)*(plot.bottom-plot.top);
          const points=pts=>pts.map(p=>`${X(p[0])},${Y(p[1])}`).join(' ');
          svg.append(svgNode('rect',{
            x:plot.left,y:plot.top,width:plot.right-plot.left,height:plot.bottom-plot.top,
            fill:'#fff',stroke:'#9baec2'
          }));
          const number=n=>Math.abs(n)<1e-10?'0':Number(n.toPrecision(2)).toString();
          for(let i=0;i<=4;i++){
            const x=xmin+(xmax-xmin)*i/4,y=ymin+(ymax-ymin)*i/4;
            svg.append(
              svgNode('line',{x1:X(x),x2:X(x),y1:plot.top,y2:plot.bottom,stroke:'#e8edf3'}),
              svgNode('line',{x1:plot.left,x2:plot.right,y1:Y(y),y2:Y(y),stroke:'#e8edf3'})
            );
            const xTick=svgNode('text',{
              class:'animation-axis-tick',x:X(x),y:382,
              'text-anchor':i===0 ? 'start' : i===4 ? 'end' : 'middle'
            });
            const yTick=svgNode('text',{
              class:'animation-axis-tick',x:plot.left-12,y:Y(y),
              'text-anchor':'end','dominant-baseline':'central'
            });
            xTick.textContent=number(x);
            yTick.textContent=number(y);
            svg.append(xTick,yTick);
          }
          const xCenter=(plot.left+plot.right)/2, yCenter=(plot.top+plot.bottom)/2;
          const xlabel=axisLabel(data.xLabel,{x:xCenter,y:431});
          const ylabel=axisLabel(data.yLabel,{x:42,y:yCenter,transform:`rotate(-90 42 ${yCenter})`});
          svg.append(xlabel,ylabel);
          for (const shape of data.staticSets || []) {
            svg.append(svgNode('polygon', {
              points: points(shape.points), fill: shape.color || '#91c58b', 'fill-opacity': shape.dashed ? '.08' : '.2',
              stroke: shape.color || '#43814b', 'stroke-width': shape.dashed ? 1.7 : 1.2,
              'stroke-dasharray': shape.dashed ? '5 3' : 'none'
            }));
          }
          const sets = data.sets || [];
          const envelopes = sets.map(shape => {
            const polygon = svgNode('polygon', {
              points: points(shape.points), fill: shape.color || '#397cce', stroke: shape.color || '#397cce',
              visibility: 'hidden'
            });
            highlightEnvelope(polygon, false);
            svg.append(polygon);
            return polygon;
          });
          const showTrajectoryStarts = data.showTrajectoryStarts === true;
          const traces = (data.series || []).map((series, index) => {
            const color = series.color || '#c64b29';
            const line = svgNode('polyline', {
              fill: 'none', stroke: color, 'stroke-width': showTrajectoryStarts ? 1.45 : index ? 1.2 : 2,
              'stroke-opacity': showTrajectoryStarts ? .78 : index ? .45 : 1, 'vector-effect': 'non-scaling-stroke'
            });
            const dot = svgNode('circle', showTrajectoryStarts
              ? {r: 3.8, fill: color, stroke: '#fff', 'stroke-width': 1.2}
              : {r: index ? 2 : 4, fill: color});
            const samples = series.samples.map(([time, x, y]) => ({time, x: X(x), y: Y(y)}));
            const pointStrings = samples.map(({x, y}) => `${x},${y}`);
            svg.append(line);
            if (!showTrajectoryStarts) svg.append(dot);
            return {line, dot, color, samples, pointStrings, shown: -1};
          });
          if (showTrajectoryStarts) {
            for (const {samples: [first], color} of traces) {
              if (first) svg.append(svgNode('circle', {cx: first.x, cy: first.y, r: 4.5, fill: '#fff', stroke: color, 'stroke-width': 1.6}));
            }
            svg.append(...traces.map(trace => trace.dot));
          }
          let endpointLabel;
          if (data.endFrameLabel) {
            endpointLabel = svgNode('text', {
              x: plot.right, y: 24, 'text-anchor': 'end', fill: '#245a9a',
              'font-size': 20, 'font-weight': 600, class: 'animation-end-label', visibility: 'hidden'
            });
            endpointLabel.textContent = data.endFrameLabel;
            svg.append(endpointLabel);
          }
          let shownEnvelopes = 0;
          panel.append(svg);
          axisObserver?.observe(svg);
          draw = p => {
            if (endpointLabel) {
              const visibility = p === 1 ? 'visible' : 'hidden';
              if (endpointLabel.getAttribute('visibility') !== visibility) endpointLabel.setAttribute('visibility', visibility);
            }
            const sequenceIndex = Math.min(data.times.length - 1, Math.floor(p * data.times.length));
            const t = data.timeKind === 'sequence'
              ? data.times[sequenceIndex]
              : data.times[0] + p * (data.times.at(-1) - data.times[0]);
            const nextCount = countThroughTime(sets, t);
            if (nextCount !== shownEnvelopes) {
              if (shownEnvelopes) highlightEnvelope(envelopes[shownEnvelopes - 1], false);
              const visibility = nextCount > shownEnvelopes ? 'visible' : 'hidden';
              for (let i = Math.min(nextCount, shownEnvelopes); i < Math.max(nextCount, shownEnvelopes); i++) {
                envelopes[i].setAttribute('visibility', visibility);
              }
              if (nextCount) highlightEnvelope(envelopes[nextCount - 1], true);
              shownEnvelopes = nextCount;
            }
            for (const trace of traces) {
              const count = countThroughTime(trace.samples, t);
              if (count === trace.shown) continue;
              trace.shown = count;
              trace.line.setAttribute('points', trace.pointStrings.slice(0, count).join(' '));
              const current = trace.samples[count - 1];
              const showCurrent = current && (!showTrajectoryStarts || current.time > trace.samples[0].time);
              trace.dot.setAttribute('visibility', showCurrent ? 'visible' : 'hidden');
              if (current) {
                trace.dot.setAttribute('cx', current.x);
                trace.dot.setAttribute('cy', current.y);
              }
            }
            showTime(data.timeKind === 'sequence'
              ? (data.stepLabels?.[sequenceIndex] || `Set ${sequenceIndex + 1}/${data.times.length}`)
              : `t = ${t.toFixed(2)} s`);
          };
        }
        const legend=document.createElement('div');legend.className='animation-legend';
        for(const item of data.legend||[]){const label=document.createElement('span');const swatch=document.createElement('i');swatch.style.background=item.color;label.append(swatch,document.createTextNode(item.label));legend.append(label);}
        // Show the complete result when autoplay is disabled by the motion preference.
        paint(reduced.matches ? 1 : 0);
        // Keep the poster visible until the initial snapshot can actually be displayed.
        if(frameImage)await frameImage.decode();
        host.append(heading,controls);
        const playbackSlot=preview && host.closest?.('article')?.querySelector('.preview-playback');
        let placeControls;
        if(playbackSlot){
          playbackSlot.setAttribute('role','group');
          playbackSlot.setAttribute('aria-label',data.title+' playback controls');
          placeControls=()=>desktop.matches ? playbackSlot.append(controls) : heading.after(controls);
          placeControls();
          desktop.addEventListener('change',placeControls);
        }
        plotContainer.append(panel);
        host.append(legend);
        frameImage?.addEventListener('error',()=>{
          if(placeControls)desktop.removeEventListener('change',placeControls);
          heading.remove();
          legend.remove();
          showSavedResult();
        },{once:true});
        if(host.dataset.animationNote)host.setAttribute('aria-describedby',host.dataset.animationNote);
        if(poster)poster.hidden=true;host.dataset.state='ready';host.setAttribute('aria-busy','false');ready=true;play.disabled=false;seek.disabled=false;reset.disabled=false;
        host.dispatchEvent(new CustomEvent('animationready',{detail:{caseId:data.caseId}}));
        syncPlayback();
      }catch(error){
        showSavedResult();
      }
      finally{loading=false;}
    }
    const observer=new IntersectionObserver(entries=>{
      visible=entries.at(-1).isIntersecting;
      if(visible)load();
      syncPlayback();
    },{threshold:.15});
    observer.observe(host);
    if (preview && desktop.matches) {
      // Prepare nearby previews before the actual visibility observer starts playback.
      previewObserver ??= new IntersectionObserver(entries => {
        if (!desktop.matches) return;
        for (const {target, isIntersecting} of entries) {
          if (!isIntersecting) continue;
          previewObserver.unobserve(target);
          previewLoaders.get(target)?.();
          previewLoaders.delete(target);
        }
      }, {rootMargin:'240px 0px'});
      previewLoaders.set(host, async () => {
        await load();
        // The visibility observer may have joined an unsuccessful early request.
        if (visible && !ready) load();
      });
      previewObserver.observe(host);
    }
  });
})();
