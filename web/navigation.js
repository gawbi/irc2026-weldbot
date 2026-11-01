// Normal same-origin links preserve browser history and direct page URLs.
const currentPath=location.pathname.replace(/\/+$/,'')||'/';
for(const link of document.querySelectorAll('.site-nav .site-link')){
  const path=new URL(link.href,location.href).pathname.replace(/\/+$/,'')||'/';
  if(path===currentPath)link.setAttribute('aria-current','page');
  else link.removeAttribute('aria-current');
}
