// Each server supplies its own adapter. URL parameters never enable hardware.
const ConsoleUI=(()=>{
  const get=id=>document.getElementById(id);
  function focused(){
    return document.hasFocus()&&!document.hidden&&
      !document.activeElement?.matches('input,textarea,select,[contenteditable],iframe');
  }
  function mount({hardware,navigation}){
    const root=document.documentElement;
    root.dataset.platform=hardware?'hardware':'simulation';
    root.dataset.navigation=navigation?'enabled':'disabled';
    document.querySelectorAll(hardware?'.simOnly':'.realOnly').forEach(el=>el.remove());
    if(hardware)get('catalog').remove();
    get('measure').textContent=navigation?'单击测距 · 框选松开即导航':'仅 RGB · 框选导航不可用';
    get('focusPad').onclick=()=>get('focusPad').focus({preventScroll:true});
    const tick=()=>{
      get('focusPad').textContent=focused()?'键盘已聚焦':'聚焦控制台';
      document.querySelector('time').textContent=new Date().toLocaleTimeString();
    };
    tick();setInterval(tick,250);
    get('expand').onclick=()=>document.fullscreenElement?document.exitFullscreen():document.querySelector('.feed').requestFullscreen();
    const toggle=()=>get('zoom').textContent=document.querySelector('.scan').classList.toggle('large')?'收起':'放大';
    get('zoom').onclick=toggle;
    document.addEventListener('keydown',e=>{
      if(e.key==='Escape'&&document.querySelector('.scan.large'))toggle();
    });
  }
  function keys({stop,down,escapeStops=true}){
    // Windows virtual-key injection can omit the physical scan code.
    function keyCode(e){
      if(e.code && e.code!=='Unidentified')return e.code;
      if(e.key===' ')return 'Space';
      if(e.key==='Escape')return 'Escape';
      return /^[wsadqe]$/i.test(e.key)?'Key'+e.key.toUpperCase():'';
    }
    window.addEventListener('keydown',e=>{
      const code=keyCode(e);
      if(!focused()||e.target?.isContentEditable)return;
      if(code==='Space'||(escapeStops&&code==='Escape')){
        e.preventDefault();stop();return;
      }
      if(!/^Key[WSADQE]$/.test(code)||e.repeat||e.ctrlKey||e.altKey||e.metaKey||e.isComposing)return;
      e.preventDefault();down({code,shiftKey:e.shiftKey});
    },true);
    document.querySelectorAll('.keys kbd').forEach(k=>{
      const key=k.textContent.trim().toUpperCase();
      const code=k.dataset.code||(/^[WSADQE]$/.test(key)?'Key'+key:'');
      if(!code)return;
      k.tabIndex=0;
      k.setAttribute('role','button');
      k.onclick=e=>{
        get('focusPad')?.focus({preventScroll:true});
        down({code,shiftKey:e.shiftKey});
      };
    });
    get('stop').onclick=stop;
  }
  function actions(items,execute){
    for(const {id,label,extended,duration} of items){
      const button=document.createElement('button');
      button.id=id;
      button.dataset.name=label;
      button.textContent=label;
      button.disabled=true;
      button.onclick=()=>execute(id);
      if(extended){
        const note=document.createElement('code');
        note.textContent=duration.toFixed(1)+' s';
        button.append(note);
        get('gestures').append(button);
      }else get('skills').append(button);
    }
  }
  function gear(button,linear,angular){
    button.querySelector('code').textContent=linear.toFixed(2)+' m/s · '+angular.toFixed(2)+' rad/s';
  }
  return {mount,keys,focused,actions,gear};
})();
