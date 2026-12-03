// Shared clipboard action for the profile, quick modal and standalone portfolio.
export function enableEmailCopy(){
 document.addEventListener('click',async event=>{
  const button=event.target.closest('[data-copy-email]');if(!button)return;
  const email=button.dataset.copyEmail;
  const row=button.closest('.about-icons,.ex-links')||button.parentElement;
  let status=row.nextElementSibling;
  if(!status?.classList.contains('email-copy-status')){status=document.createElement('div');status.className='email-copy-status';status.setAttribute('role','status');status.setAttribute('aria-live','polite');row.after(status);}
  clearTimeout(status.copyTimer);
  try{
   try{await navigator.clipboard.writeText(email)}catch{
    const field=document.createElement('textarea');field.value=email;field.style.cssText='position:fixed;left:0;top:0;opacity:0';(button.closest('dialog')||document.body).append(field);field.select();let copied;try{copied=document.execCommand('copy')}finally{field.remove();button.focus()}if(!copied)throw new Error('Clipboard unavailable');
   }
   status.textContent=`Email "${email}" has been copied`;
   button.classList.add('copied');
  }catch{status.textContent=`Unable to copy automatically. Email: ${email}`;}
  status.hidden=false;status.copyTimer=setTimeout(()=>{status.hidden=true;button.classList.remove('copied')},3500);
 });
}
