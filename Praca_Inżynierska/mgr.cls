%% This is file `mgr.cls',
%%
%% Plik LaTeX'owej klasy dokumentu wspomagającej pisanie pracy magisterskiej
%% oraz pracy inżynierskiej
%% na wydziale Elektroniki, Fotoniki i Mikrosystemów
%% Politechniki Wrocławskiej
%%
%% Autor: Adam Ratajczak
%% www:https://kam.pwr.edu.pl/adam-ratajczak/#tab-dyplomanci
%% Ostatnia modyfikacja: 30.09.2026
%%
%% Do pliku klasy dołączone są:
%%  * plik instrukcji manual.pdf
%%  * przykład użycia main.tex
%%
%% UWAGA: Zawsze należy stosować wytyczne dziekanatu. Klasa ma ułatwić
%% redagowanie pracy, nie jest jednak tworem oficjalnie zaakceptowanym
%% przez stosownego Dziekana.
%% 
%% Owocnej pracy.
%% 

\NeedsTeXFormat{LaTeX2e}[1995/12/01]
\ProvidesClass{mgr}
              [2005/12/01
 Non-Standard LaTeX document class]


\newcommand\@ptsize{}
\newif\if@openright
\newif\if@mainmatter \@mainmattertrue
%%\newif\if@archive \@archivefalse
\newif\if@eng \@engfalse
\newif\if@pl \@pltrue
\newif\if@en \@enfalse
%%\DeclareOption{8pt}{\renewcommand\@ptsize{8}}
\DeclareOption{10pt}{\renewcommand\@ptsize{0}}
\DeclareOption{11pt}{\renewcommand\@ptsize{1}}
\DeclareOption{12pt}{\renewcommand\@ptsize{2}}
\DeclareOption{printmode}{\renewcommand\@ptsize{2}%
        \@twosidetrue  \@mparswitchtrue%
        \@openrighttrue
        \setlength\overfullrule{0pt}}
\DeclareOption{oneside}{\@twosidefalse \@mparswitchfalse}
\DeclareOption{twoside}{\@twosidetrue  \@mparswitchtrue}
\DeclareOption{openright}{\@openrighttrue}
\DeclareOption{openany}{\@openrightfalse}
\DeclareOption{leqno}{\input{leqno.clo}}
\DeclareOption{fleqn}{\input{fleqn.clo}}
%%\DeclareOption{archivemode}{\renewcommand\@ptsize{8}%
%%        \@twosidetrue  \@mparswitchtrue%
%%        \@openrightfalse \@archivetrue%
%%        \setlength\overfullrule{0pt}}
\DeclareOption{eng}{\@engtrue}
%warianty jezykowe
\DeclareOption{pl}{\@pltrue \@enfalse}
\DeclareOption{en}{\@entrue \@plfalse}

\DeclareOption{draft}{\setlength\overfullrule{5pt}}
\DeclareOption{final}{\setlength\overfullrule{0pt}}
\DeclareOption{openbib}{%
  \AtEndOfPackage{%
   \renewcommand\@openbib@code{%
      \advance\leftmargin\bibindent
      \itemindent -\bibindent
      \listparindent \itemindent
      \parsep \z@
      }%
   \renewcommand\newblock{\par}}%
}
\ExecuteOptions{12pt,twoside,final,openright}
\ProcessOptions
%rozmiar kartki
\setlength\paperheight {297mm}
\setlength\paperwidth  {210mm}
%wybranie odpowiedniej wielkości czcionki
  \input{bk1\@ptsize.clo}

%plik czcionki
\RequirePackage{fontspec}
\setmainfont{EBGaramond}[
Path = ./fonts/,
BoldFont = *-Bold,
ItalicFont = *-Italic,
BoldItalicFont = *-BoldItalic,
Extension = .ttf ]

%standardowe rozmiary i wartości liczników
\setlength\lineskip{1\p@}
\setlength\normallineskip{1\p@}
\renewcommand\baselinestretch{}
\setlength\parskip{0\p@ \@plus \p@}
\@lowpenalty   51
\@medpenalty  151
\@highpenalty 301
\setcounter{topnumber}{2}
\renewcommand\topfraction{.7}
\setcounter{bottomnumber}{1}
\renewcommand\bottomfraction{.3}
\setcounter{totalnumber}{3}
\renewcommand\textfraction{.2}
\renewcommand\floatpagefraction{.5}
\setcounter{dbltopnumber}{2}
\renewcommand\dbltopfraction{.7}
\renewcommand\dblfloatpagefraction{.5}
%definicje nagłówków i stopek
\if@twoside
  \def\ps@headings{%
      \let\@oddfoot\@empty\let\@evenfoot\@empty
      \def\@evenhead{\vbox{{\small\bfseries\thepage\hfill\leftmark}%
      \\ \hbox{\vrule height3pt width0pt}\leavevmode \leaders \hrule \hfill \kern \z@ \hbox{}}}%
      \def\@oddhead{\vbox{{\small\bfseries\rightmark\hfill\thepage}%
      \\ \hbox{\vrule height3pt width0pt}\leavevmode \leaders \hrule \hfill \kern \z@ \hbox{}}}%
      \let\@mkboth\markboth
    \def\chaptermark##1{%
      \markboth {%
        \ifnum \c@secnumdepth >\m@ne
          \if@mainmatter
            \thechapter. \ %
          \fi
        \fi
        ##1}{}}%
    \def\sectionmark##1{%
      \markright {%
        \ifnum \c@secnumdepth >\z@
          \thesection. \ %
        \fi
        ##1}}}
\else
  \def\ps@headings{%
    \let\@oddfoot\@empty
    \def\@oddhead{\vbox{{\small\bfseries\rightmark\hfill\thepage}%
      \\ \hbox{\vrule height3pt width0pt}\leavevmode \leaders \hrule \hfill \kern \z@ \hbox{}}}%
    \let\@mkboth\markboth
    \def\chaptermark##1{%
      \markright {%
        \ifnum \c@secnumdepth >\m@ne
          \if@mainmatter
            \thechapter. \ %
          \fi
        \fi
        ##1}}}
\fi
\def\ps@myheadings{%
    \let\@oddfoot\@empty\let\@evenfoot\@empty
    \def\@evenhead{\thepage\hfil\slshape\leftmark}%
    \def\@oddhead{{\slshape\rightmark}\hfil\thepage}%
    \let\@mkboth\@gobbletwo
    \let\chaptermark\@gobble
    \let\sectionmark\@gobble
    }

%marginesy itp
\topmargin -18mm
\addtolength{\headheight}{2pt}
\headsep 3mm
\oddsidemargin 0pt
\addtolength{\oddsidemargin}{-1in}
\addtolength{\oddsidemargin}{2.5cm}
\evensidemargin 0pt
\addtolength{\evensidemargin}{-1in}
\addtolength{\evensidemargin}{2.5cm}
\textwidth 16cm
\textheight 25cm 

%definicje danych do utworzenia strony tytułowej
\newlength{\lineskipWnaglowek}
\setlength{\lineskipWnaglowek}{6.7mm}
\if@pl
\newcommand{\@naglowek}{PRACA DYPLOMOWA \\[\lineskipWnaglowek] MAGISTERSKA}
\newcommand{\@napisProwadzacy}{Opiekun:}
\fi
\if@en
\newcommand{\@naglowek}{MASTER \\[\lineskipWnaglowek] THESIS}
\newcommand{\@napisProwadzacy}{Supervisor:}
\fi

\if@eng
\if@pl
\renewcommand{\@naglowek}{PRACA DYPLOMOWA \\[\lineskipWnaglowek] IN\.ZYNIERSKA}
\fi
\if@en
\renewcommand{\@naglowek}{BACHELOR\\[\lineskipWnaglowek] THESIS}
\fi
\fi

\renewcommand{\@author}{Brak autora\typeout{MGR.cls Warning: Brak podanego nazwiska autora, użyj polecenia author}}
\renewcommand{\author}[1]{\renewcommand{\@author}{#1}}

\renewcommand{\@title}{Brak tytułu pracy dyplomowej\typeout{MGR.cls Warning: Brak podanego  tytułu pracy dyplomowej, użyj polecenia title}}  
\renewcommand{\title}[1]{\renewcommand{\@title}{#1}}

\newcommand{\@supervisor}{Brak prowadzącego\typeout{MGR.cls Warning: Brak podanego nazwiska prowadzącego, użyj polecenia supervisor}}
\newcommand{\supervisor}[1]{\renewcommand{\@supervisor}{#1}}

\newcommand{\@field}{Brak kierunku\typeout{MGR.cls Warning: Brak podanej nazwy kierunku studiów, użyj polecenia field}}
\newcommand{\field}[1]{\renewcommand{\@field}{#1}}
\newcommand{\@specialisation}{Brak specjalności\typeout{MGR.cls Warning: Brak podanej nazwy specjalności, użyj polecenia specialisation}}
\newcommand{\specialisation}[1]{\renewcommand{\@specialisation}{#1}}
\renewcommand{\@date}{\the\year}
\renewcommand{\date}[1]{\renewcommand{\@date}{#1}}


%definicja tworząca stronę tytułową
\def\maketitle{%

%usunięcie warningów podczas składania strony tytułowej
\newcount{\@temphbadness}
\newcount{\@tempvbadness}
\newlength{\@temphfuzz}
\@temphbadness=\hbadness
\@tempvbadness=\vbadness
\@temphfuzz\hfuzz
\hbadness=10000
\vbadness=10000
\hfuzz=400pt
%Ustawienie nowych marginesów dla strony tytułowej
\newlength{\@temptextwidth}
\@temptextwidth=\textwidth
\textwidth=\paperwidth
\newlength{\@temptextheight}
\newlength{\@temptopmargin}
\@temptopmargin=\topmargin
\topmargin=-1in
\newlength{\@tempheadheight}
\@tempheadheight=\headheight
\headheight=0pt
\newlength{\@tempheadsep}
\@tempheadsep=\headsep
\headsep=0pt
\newlength{\@tempoddsidemargin}
\@tempoddsidemargin=\oddsidemargin
\oddsidemargin=-1in
\newlength{\@tempevensidemargin}
\@tempevensidemargin=\evensidemargin
\evensidemargin=-1in

\if@pl
\newcommand{\@university}{%
    {\bf {Politechnika Wroc\l{}awska}} \\[2.2mm] %
  Wydzia\l{} Elektroniki, Fotoniki i~Mikrosystem{\'o}w%
  \vspace{-6mm}%
}
\newcommand{\@fieldtext}{Kierunek:}
\newcommand{\@specialisationtext}{Specjalno\'s\'c:}
\newcommand{\@authortext}{{Autor:}}

\fi
\if@en
\newcommand{\@university}{%
   \Large  {\bf Wroc\l{}aw University of Science and Technology}\\[0mm]%
  \Large Faculty of Electronics, Photonics and Microsystems%
  \vspace{-6mm}%
}
\newcommand{\@fieldtext}{\mbox{Field of study:}}
\newcommand{\@specialisationtext}{Speciality:}
\newcommand{\@authortext}{{Author:}}

\fi



%właściwe składanie strony tytułowej
\begin{titlepage}% 

%\layout
\vbox{\vrule height11.5mm width0mm\\ \nopagebreak% odstęp od góry strony
\begin{minipage}[t][64mm]{\textwidth} %górna ramka z uczelnią, wydziałem, kierunkiem i specjalnością oraz tekst "PRACA DYPLOMOWA ..." zdefiniowane z pływającymi odległościami z możliwością wielolinijkowych kierunek i specjalność
\begin{center}
\begin{minipage}[c][17mm]{16cm}
     \begin{center}                              %
         {\fontsize{16}{22}\selectfont\@university}%
     \end{center}                                %
   \mbox{}{\leavevmode\leaders\hrule height 1.5pt\hfill\kern\z@}\mbox{}              %
\end{minipage}\\[4.5mm]
\begin{minipage}[t][\totalheight]{20cm}
\mbox{}
%\vfill
%korekcja rozmieszczenia napisów Kierunek: i Specjalność: w zależności od wysokości (liczby linijek) w nazwie kierunku lub specjalności
\newlength{\@tempheightkier}
\newlength{\@tempheighttkier}
\settoheight{\@tempheighttkier}{\vbox{\@fieldtext}}
\settoheight{\@tempheightkier}{\vbox{\large \vrule height \@tempheighttkier width 0pt \@field}}
\settodepth{\@tempheighttkier}{\vbox{\large \vrule height \@tempheighttkier width 0pt \@field}}
\addtolength{\@tempheightkier}{\@tempheighttkier}
\settoheight{\@tempheighttkier}{\vbox{\@fieldtext}}
\addtolength{\@tempheightkier}{-\@tempheighttkier}
%
\newlength{\@tempheightspec}
\newlength{\@tempheighttspec}
\settoheight{\@tempheighttspec}{\vbox{\@specialisationtext}}
\settoheight{\@tempheightspec}{\vbox{\large \vrule height \@tempheighttspec width 0pt \@specialisation}}
\settodepth{\@tempheighttspec}{\vbox{\large \vrule height \@tempheighttspec width 0pt \@specialisation}}
\addtolength{\@tempheightspec}{\@tempheighttspec}
\settoheight{\@tempheighttspec}{\vbox{\@specialisationtext}}
\addtolength{\@tempheightspec}{-\@tempheighttspec}
%tabelka składająca kierunek i specjalność
\mbox{}\hspace{3.5mm}\begin{tabular}{p{3.0cm}p{13cm}}
\parbox{3.0cm}{{\fontsize{14}{18}\selectfont\@fieldtext} \vrule depth \@tempheightkier width 0pt} & \parbox{12.5cm}{\large \vrule height \@tempheighttkier width 0pt {\fontsize{14}{18}\selectfont\@field}}\\[1.6mm]
\parbox{3.0cm}{{\fontsize{14}{18}\selectfont\@specialisationtext} \vrule depth \@tempheightspec width 0pt } & \parbox{12.5cm}{\large \vrule height \@tempheighttspec width 0pt {\fontsize{14}{18}\selectfont\@specialisation}} 
\end{tabular}\mbox{}\\[5mm] 
\end{minipage}\end{center}
\end{minipage}\nopagebreak\linebreak
\begin{minipage}[t][59mm]{\textwidth}
\begin{center}
{\fontsize{32}{38}\selectfont\@naglowek}
\end{center}
\end{minipage}\nopagebreak\linebreak
\begin{minipage}[t][34mm]{\paperwidth} %ramka z tytułem
\begin{center}
\begin{minipage}[t][32mm]{16cm}
\begin{center}
{\fontsize{16}{22}\selectfont{\@title}}
\end{center}
\end{minipage}
\end{center}
\end{minipage}\nolinebreak\linebreak
\begin{minipage}[t][27.5mm]{\paperwidth} %ramka z autorem
\begin{center}
{\fontsize{14}{18}\selectfont{\@authortext}}\\[4mm]
{\fontsize{14}{18}\selectfont{\@author}}
\end{center}
\end{minipage}\nolinebreak
\nopagebreak\linebreak
\begin{minipage}[t][75mm]{\paperwidth} %ramka z promotorem
\begin{center}
{\fontsize{14}{18}\selectfont{\@napisProwadzacy}}\\[4mm]
{\fontsize{14}{18}\selectfont{\@supervisor}}
\end{center}
\end{minipage}\nolinebreak
\nopagebreak\linebreak
\begin{minipage}[t][36mm]{\paperwidth}
\begin{center}
\begin{minipage}[t][20mm]{16cm} % ramka stopka, rok wrzucany automatycznie lub z polecenia \date
 \noindent
  \mbox{}{\leavevmode\leaders\hrule height 1.5pt\hfill\kern\z@}\mbox{}\\[-9mm]
   \begin{center}
   {\fontsize{16}{22}\selectfont{Wroc\l{}aw \@date}}
    \end{center}
\end{minipage}
\end{center}
\end{minipage}}
\nopagebreak \vskip -30cm \pagebreak %zabieg niepozwalający łamać strony

\end{titlepage}%koniec właściwego składania strony tytułowej
%
%powrót do wcześniejszych wartości aby znów zgłaszać błędy o Over i Under fullach
\hbadness=\@temphbadness
\vbadness=\@tempvbadness
\hfuzz\@temphfuzz
%powrót do standardowych marginesów itp
\topmargin=\@temptopmargin
\headheight=\@tempheadheight
\headsep=\@tempheadsep
\oddsidemargin=\@tempoddsidemargin
\evensidemargin=\@tempevensidemargin
\textwidth=\@temptextwidth

  \setcounter{footnote}{0}%
  \global\let\thanks\relax
  \global\let\maketitle\relax
  \global\let\@thanks\@empty
  \global\let\@author\@empty
  \global\let\@date\@empty
  \global\let\@title\@empty
  \global\let\title\relax
  \global\let\author\relax
  \global\let\date\relax
  \global\let\and\relax
} %koniec\def\maketitle

%nowe polecenie dla złożenia opcjonalnej dedykacji
\newcommand{\dedication}[2]{%
  \if@openright\cleardoublepage\else\clearpage\fi
  \thispagestyle{empty}%
  \setcounter{page}\@ne
  \mbox{}\vfill
  \hfill
  \parbox{#1}{\itshape#2}\hspace{1.5cm}
  \if@openright\vspace{1.5cm}\cleardoublepage\else\vspace{5.5cm}\clearpage\fi
  \setcounter{page}\@ne
}

%definicja otoczeń streszczenie i abstract
\newenvironment{streszczenie}{\thispagestyle{empty}\vspace{1em}\paragraph{\fontsize{20}{26}\selectfont{Streszczenie}\\[1em]}}{}
\newenvironment{abstract}{\thispagestyle{empty}\vspace{1em}\paragraph{\fontsize{20}{26}\selectfont{Abstract}\\[1em]}}{}

%definicja poleceń kluczowe i keywords
\def\kluczowe#1{\vspace{1em}\noindent {\bf S\l{}owa kluczowe:}~#1}
\def\keywords#1{\vspace{1em}\noindent {\bf Keywords:}~#1}
%
%kod nie zmieniony z klasy book.cls, czyli definicje poleceń podziału dokumentu i innych poleceń i otoczeń
\newcommand*\chaptermark[1]{}
\setcounter{secnumdepth}{2}
\newcounter {part}
\newcounter {chapter}
\newcounter {section}[chapter]
\newcounter {subsection}[section]
\newcounter {subsubsection}[subsection]
\newcounter {paragraph}[subsubsection]
\newcounter {subparagraph}[paragraph]
\renewcommand \thepart {\@Roman\c@part}
\renewcommand \thechapter {\@arabic\c@chapter}
\renewcommand \thesection {\thechapter.\@arabic\c@section}
\renewcommand\thesubsection   {\thesection.\@arabic\c@subsection}
\renewcommand\thesubsubsection{\thesubsection .\@arabic\c@subsubsection}
\renewcommand\theparagraph    {\thesubsubsection.\@arabic\c@paragraph}
\renewcommand\thesubparagraph {\theparagraph.\@arabic\c@subparagraph}
\newcommand\@chapapp{\chaptername}
\newcommand\frontmatter{%
    \cleardoublepage
  \@mainmatterfalse
  \pagenumbering{roman}}
\newcommand\mainmatter{%
    \cleardoublepage
  \@mainmattertrue
  \pagenumbering{arabic}}
\newcommand\backmatter{%
  \if@openright
    \cleardoublepage
  \else
    \clearpage
  \fi
  \@mainmatterfalse}
\newcommand\part{%
  \if@openright
    \cleardoublepage
  \else
    \clearpage
  \fi
  \thispagestyle{plain}%
  \if@twocolumn
    \onecolumn
    \@tempswatrue
  \else
    \@tempswafalse
  \fi
  \null\vfil
  \secdef\@part\@spart}

\def\@part[#1]#2{%
    \ifnum \c@secnumdepth >-2\relax
      \refstepcounter{part}%
      \addcontentsline{toc}{part}{\thepart\hspace{1em}#1}%
    \else
      \addcontentsline{toc}{part}{#1}%
    \fi
    \markboth{}{}%
    {\centering
     \interlinepenalty \@M
     \normalfont
     \ifnum \c@secnumdepth >-2\relax
       \huge\bfseries \partname\nobreakspace\thepart
       \par
       \vskip 20\p@
     \fi
     \Huge \bfseries #2\par}%
    \@endpart}
\def\@spart#1{%
    {\centering
     \interlinepenalty \@M
     \normalfont
     \Huge \bfseries #1\par}%
    \@endpart}
\def\@endpart{\vfil\newpage
              \if@twoside
               \if@openright
                \null
                \thispagestyle{empty}%
                \newpage
               \fi
              \fi
              \if@tempswa
                \twocolumn
              \fi}
\newcommand\chapter{\if@openright\cleardoublepage\else\clearpage\fi
                    \thispagestyle{empty}%
                    \global\@topnum\z@
                    \@afterindentfalse
                    \secdef\@chapter\@schapter}
\def\@chapter[#1]#2{\ifnum \c@secnumdepth >\m@ne
                       \if@mainmatter
                         \refstepcounter{chapter}%
                         \typeout{\@chapapp\space\thechapter.}%
                         \addcontentsline{toc}{chapter}%
                                   {\protect\numberline{\thechapter}#1}%
                       \else
                         \addcontentsline{toc}{chapter}{#1}%
                       \fi
                    \else
                      \addcontentsline{toc}{chapter}{#1}%
                    \fi
                    \chaptermark{#1}%
                    \addtocontents{lof}{\protect\addvspace{10\p@}}%
                    \addtocontents{lot}{\protect\addvspace{10\p@}}%
                    \if@twocolumn
                      \@topnewpage[\@makechapterhead{#2}]%
                    \else
                      \@makechapterhead{#2}%
                      \@afterheading
                    \fi}
\def\@makechapterhead#1{%
  \vspace*{50\p@}%
  {\parindent \z@ \raggedright \normalfont
    \ifnum \c@secnumdepth >\m@ne
      \if@mainmatter
        \huge\bfseries \@chapapp\space \thechapter
        \par\nobreak
        \vskip 20\p@
      \fi
    \fi
    \interlinepenalty\@M
    \Huge \bfseries #1\par\nobreak
    \vskip 40\p@
  }}
\def\@schapter#1{\if@twocolumn
                   \@topnewpage[\@makeschapterhead{#1}]%
                 \else
                   \@makeschapterhead{#1}%
                   \@afterheading
                 \fi}
\def\@makeschapterhead#1{%
  \vspace*{50\p@}%
  {\parindent \z@ \raggedright
    \normalfont
    \interlinepenalty\@M
    \Huge \bfseries  #1\par\nobreak
    \vskip 40\p@
  }}
\newcommand\section{\@startsection {section}{1}{\z@}%
                                   {-3.5ex \@plus -1ex \@minus -.2ex}%
                                   {2.3ex \@plus.2ex}%
                                   {\normalfont\Large\bfseries}}
\newcommand\subsection{\@startsection{subsection}{2}{\z@}%
                                     {-3.25ex\@plus -1ex \@minus -.2ex}%
                                     {1.5ex \@plus .2ex}%
                                     {\normalfont\large\bfseries}}
\newcommand\subsubsection{\@startsection{subsubsection}{3}{\z@}%
                                     {-3.25ex\@plus -1ex \@minus -.2ex}%
                                     {1.5ex \@plus .2ex}%
                                     {\normalfont\normalsize\bfseries}}
\newcommand\paragraph{\@startsection{paragraph}{4}{\z@}%
                                    {3.25ex \@plus1ex \@minus.2ex}%
                                    {-1em}%
                                    {\normalfont\normalsize\bfseries}}
\newcommand\subparagraph{\@startsection{subparagraph}{5}{\parindent}%
                                       {3.25ex \@plus1ex \@minus .2ex}%
                                       {-1em}%
                                      {\normalfont\normalsize\bfseries}}
\if@twocolumn
  \setlength\leftmargini  {2em}
\else
  \setlength\leftmargini  {2.5em}
\fi
\leftmargin  \leftmargini
\setlength\leftmarginii  {2.2em}
\setlength\leftmarginiii {1.87em}
\setlength\leftmarginiv  {1.7em}
\if@twocolumn
  \setlength\leftmarginv  {.5em}
  \setlength\leftmarginvi {.5em}
\else
  \setlength\leftmarginv  {1em}
  \setlength\leftmarginvi {1em}
\fi
\setlength  \labelsep  {.5em}
\setlength  \labelwidth{\leftmargini}
\addtolength\labelwidth{-\labelsep}
\@beginparpenalty -\@lowpenalty
\@endparpenalty   -\@lowpenalty
\@itempenalty     -\@lowpenalty
\renewcommand\theenumi{\@arabic\c@enumi}
\renewcommand\theenumii{\@alph\c@enumii}
\renewcommand\theenumiii{\@roman\c@enumiii}
\renewcommand\theenumiv{\@Alph\c@enumiv}
\newcommand\labelenumi{\theenumi.}
\newcommand\labelenumii{(\theenumii)}
\newcommand\labelenumiii{\theenumiii.}
\newcommand\labelenumiv{\theenumiv.}
\renewcommand\p@enumii{\theenumi}
\renewcommand\p@enumiii{\theenumi(\theenumii)}
\renewcommand\p@enumiv{\p@enumiii\theenumiii}
\newcommand\labelitemi{\textbullet}
\newcommand\labelitemii{\normalfont\bfseries \textendash}
\newcommand\labelitemiii{\textasteriskcentered}
\newcommand\labelitemiv{\textperiodcentered}
\newenvironment{description}
               {\list{}{\labelwidth\z@ \itemindent-\leftmargin
                        \let\makelabel\descriptionlabel}}
               {\endlist}
\newcommand*\descriptionlabel[1]{\hspace\labelsep
                                \normalfont\bfseries #1}
\newenvironment{verse}
               {\let\\\@centercr
                \list{}{\itemsep      \z@
                        \itemindent   -1.5em%
                        \listparindent\itemindent
                        \rightmargin  \leftmargin
                        \advance\leftmargin 1.5em}%
                \item\relax}
               {\endlist}
\newenvironment{quotation}
               {\list{}{\listparindent 1.5em%
                        \itemindent    \listparindent
                        \rightmargin   \leftmargin
                        \parsep        \z@ \@plus\p@}%
                \item\relax}
               {\endlist}
\newenvironment{quote}
               {\list{}{\rightmargin\leftmargin}%
                \item\relax}
               {\endlist}

\newenvironment{titlepage}
    {%
      \cleardoublepage
      \thispagestyle{empty}%
      \setcounter{page}\@ne
    }%
    {\newpage
     \if@twoside\setcounter{page}\z@\else
        \setcounter{page}\@ne
     \fi
    }
\newcommand\appendix{\par
  \setcounter{chapter}{0}%
  \setcounter{section}{0}%
  \gdef\@chapapp{\appendixname}%
  \gdef\thechapter{\@Alph\c@chapter}}
\setlength\arraycolsep{5\p@}
\setlength\tabcolsep{6\p@}
\setlength\arrayrulewidth{.4\p@}
\setlength\doublerulesep{2\p@}
\setlength\tabbingsep{\labelsep}
\skip\@mpfootins = \skip\footins
\setlength\fboxsep{3\p@}
\setlength\fboxrule{.4\p@}
\@addtoreset {equation}{chapter}
\renewcommand\theequation
  {\ifnum \c@chapter>\z@ \thechapter.\fi \@arabic\c@equation}
\newcounter{figure}[chapter]
\renewcommand \thefigure
     {\ifnum \c@chapter>\z@ \thechapter.\fi \@arabic\c@figure}
\def\fps@figure{tbp}
\def\ftype@figure{1}
\def\ext@figure{lof}
\def\fnum@figure{\figurename\nobreakspace\thefigure}
\newenvironment{figure}
               {\@float{figure}}
               {\end@float}
\newenvironment{figure*}
               {\@dblfloat{figure}}
               {\end@dblfloat}
\newcounter{table}[chapter]
\renewcommand \thetable
     {\ifnum \c@chapter>\z@ \thechapter.\fi \@arabic\c@table}
\def\fps@table{tbp}
\def\ftype@table{2}
\def\ext@table{lot}
\def\fnum@table{\tablename\nobreakspace\thetable}
\newenvironment{table}
               {\@float{table}}
               {\end@float}
\newenvironment{table*}
               {\@dblfloat{table}}
               {\end@dblfloat}
\newlength\abovecaptionskip
\newlength\belowcaptionskip
\setlength\abovecaptionskip{10\p@}
\setlength\belowcaptionskip{0\p@}
%tutaj jest zmiana, zostały usunięte dwukropki
\long\def\@makecaption#1#2{%
  \vskip\abovecaptionskip
  \sbox\@tempboxa{#1~~#2}%
  \ifdim \wd\@tempboxa >\hsize
    #1~~#2\par%
  \else
    \global \@minipagefalse
    \hb@xt@\hsize{\hfil\box\@tempboxa\hfil}%
  \fi
  \vskip\belowcaptionskip}
\DeclareOldFontCommand{\rm}{\normalfont\rmfamily}{\mathrm}
\DeclareOldFontCommand{\sf}{\normalfont\sffamily}{\mathsf}
\DeclareOldFontCommand{\tt}{\normalfont\ttfamily}{\mathtt}
\DeclareOldFontCommand{\bf}{\normalfont\bfseries}{\mathbf}
\DeclareOldFontCommand{\it}{\normalfont\itshape}{\mathit}
\DeclareOldFontCommand{\sl}{\normalfont\slshape}{\@nomath\sl}
\DeclareOldFontCommand{\sc}{\normalfont\scshape}{\@nomath\sc}
\DeclareRobustCommand*\cal{\@fontswitch\relax\mathcal}
\DeclareRobustCommand*\mit{\@fontswitch\relax\mathnormal}
\newcommand\@pnumwidth{1.55em}
\newcommand\@tocrmarg{2.55em}
\newcommand\@dotsep{4.5}
\setcounter{tocdepth}{2}
\newcommand\tableofcontents{%
    \chapter*{\contentsname
        \@mkboth{%
           \MakeUppercase\contentsname}{\MakeUppercase\contentsname}}%
    \@starttoc{toc}%
    }
\newcommand*\l@part[2]{%
  \ifnum \c@tocdepth >-2\relax
    \addpenalty{-\@highpenalty}%
    \addvspace{2.25em \@plus\p@}%
    \setlength\@tempdima{3em}%
    \begingroup
      \parindent \z@ \rightskip \@pnumwidth
      \parfillskip -\@pnumwidth
      {\leavevmode
       \large \bfseries #1\hfil \hb@xt@\@pnumwidth{\hss #2}}\par
       \nobreak
         \global\@nobreaktrue
         \everypar{\global\@nobreakfalse\everypar{}}%
    \endgroup
  \fi}
\newcommand*\l@chapter[2]{%
  \ifnum \c@tocdepth >\m@ne
    \addpenalty{-\@highpenalty}%
    \vskip 1.0em \@plus\p@
    \setlength\@tempdima{1.5em}%
    \begingroup
      \parindent \z@ \rightskip \@pnumwidth
      \parfillskip -\@pnumwidth
      \leavevmode \bfseries
      \advance\leftskip\@tempdima
      \hskip -\leftskip
      #1\nobreak\hfil \nobreak\hb@xt@\@pnumwidth{\hss #2}\par
      \penalty\@highpenalty
    \endgroup
  \fi}
\newcommand*\l@section{\@dottedtocline{1}{1.5em}{2.3em}}
\newcommand*\l@subsection{\@dottedtocline{2}{3.8em}{3.2em}}
\newcommand*\l@subsubsection{\@dottedtocline{3}{7.0em}{4.1em}}
\newcommand*\l@paragraph{\@dottedtocline{4}{10em}{5em}}
\newcommand*\l@subparagraph{\@dottedtocline{5}{12em}{6em}}
\newcommand\listoffigures{%
    \chapter*{\listfigurename}%
      \@mkboth{\MakeUppercase\listfigurename}%
              {\MakeUppercase\listfigurename}%
    \@starttoc{lof}%
    }
\newcommand*\l@figure{\@dottedtocline{1}{1.5em}{2.3em}}
\newcommand\listoftables{%
    \chapter*{\listtablename}%
      \@mkboth{%
          \MakeUppercase\listtablename}%
         {\MakeUppercase\listtablename}%
    \@starttoc{lot}%
    }
\let\l@table\l@figure
\newdimen\bibindent
\setlength\bibindent{1.5em}
\newenvironment{thebibliography}[1]
     {\chapter*{\bibname}%
      \@mkboth{\MakeUppercase\bibname}{\MakeUppercase\bibname}%
      \list{\@biblabel{\@arabic\c@enumiv}}%
           {\settowidth\labelwidth{\@biblabel{#1}}%
            \leftmargin\labelwidth
            \advance\leftmargin\labelsep
            \@openbib@code
            \usecounter{enumiv}%
            \let\p@enumiv\@empty
            \renewcommand\theenumiv{\@arabic\c@enumiv}}%
      \sloppy
      \clubpenalty4000
      \@clubpenalty \clubpenalty
      \widowpenalty4000%
      \sfcode`\.\@m}
     {\def\@noitemerr
       {\@latex@warning{Empty `thebibliography' environment}}%
      \endlist}
\newcommand\newblock{\hskip .11em\@plus.33em\@minus.07em}
\let\@openbib@code\@empty
\newenvironment{theindex}
               {\twocolumn[\@makeschapterhead{\indexname}]%
                \@mkboth{\MakeUppercase\indexname}%
                        {\MakeUppercase\indexname}%
                \thispagestyle{plain}\parindent\z@
                \parskip\z@ \@plus .3\p@\relax
                \columnseprule \z@
                \columnsep 35\p@
                \let\item\@idxitem}
               {\clearpage}
\newcommand\@idxitem{\par\hangindent 40\p@}
\newcommand\subitem{\@idxitem \hspace*{20\p@}}
\newcommand\subsubitem{\@idxitem \hspace*{30\p@}}
\newcommand\indexspace{\par \vskip 10\p@ \@plus5\p@ \@minus3\p@\relax}
\renewcommand\footnoterule{%
  \kern-3\p@
  \hrule\@width.4\columnwidth
  \kern2.6\p@}
\@addtoreset{footnote}{chapter}
\newcommand\@makefntext[1]{%
    \parindent 1em%
    \noindent
    \hb@xt@1.8em{\hss\@makefnmark}#1}
\newcommand\contentsname{Contents}
\newcommand\listfigurename{List of Figures}
\newcommand\listtablename{List of Tables}
\newcommand\bibname{Bibliography}
\newcommand\indexname{Index}
\newcommand\figurename{Figure}
\newcommand\tablename{Table}
\newcommand\partname{Part}
\newcommand\chaptername{Chapter}
\newcommand\appendixname{Appendix}
\def\today{\ifcase\month\or
  January\or February\or March\or April\or May\or June\or
  July\or August\or September\or October\or November\or December\fi
  \space\number\day, \number\year}
\setlength\columnsep{10\p@}
\setlength\columnseprule{0\p@}
\pagestyle{headings}
\pagenumbering{arabic}
\if@twoside
\else
  \raggedbottom
\fi
\if@twocolumn
  \twocolumn
  \sloppy
  \flushbottom
\else
  \onecolumn
\fi


\newcommand{\spiskodow}{
    \newpage
    \chapterstyle{noNumbered}
    \setlength\parindent{0pt}
    \addcontentsline{toc}{chapter}{\lstlistlistingname}
    \lstlistoflistings
    
}




%poniżej kod usuwający paginę z pustych stron na końcu rozdziałów przy włączonej opcji openright, zaczerpnięte od American Mathematical Society ze strony http://www.ams.org/authors/author-faq.html
\let\cleardouble@page\cleardoublepage
\AtBeginDocument{%
  \ifx\cleardouble@page\cleardoublepage
    \def\cleardoublepage{\clearpage
      {\pagestyle{empty}\cleardouble@page}}%
  \fi
  \if@pl
  \renewcommand\bibname{Literatura}
  \fi
}
\endinput
%%
%% End of file `mgr.cls'.