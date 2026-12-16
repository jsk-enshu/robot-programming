// スマートフォン（幅 992px 未満）でサイドバーのボタンが効かない問題の回避．
//
// pydata-sphinx-theme 0.17 は document.querySelector(".primary-toggle") で
// 最初の 1 個のボタンにだけクリック処理を付ける．sphinx-book-theme 1.3 では
// その最初のボタンはページ上部のヘッダにあって狭い画面では非表示になり，
// 実際に見えている記事ヘッダ側のボタン（☰ や目次アイコン）には何も付かない．
// そのため iPhone などではサイドバー（目次）が開けず，他のページへ移動できない．
// 見えている側のボタンのクリックを，処理が付いている最初のボタンへ転送する．
document.addEventListener('DOMContentLoaded', function() {
    ['.primary-toggle', '.secondary-toggle'].forEach(function(selector) {
        const handled = document.querySelector(selector);
        if (!handled) {
            return;
        }
        document.querySelectorAll(selector).forEach(function(button) {
            if (button === handled) {
                return;
            }
            button.addEventListener('click', function(event) {
                event.preventDefault();
                event.stopPropagation();
                handled.click();
            });
        });
    });
});
